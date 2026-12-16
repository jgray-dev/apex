"""Apex: bring the Jetlink big model in mid-drive via a silent shadow run (no disengage, no alerts).

Ported from Perihelion's ShadowUpgrade:
  1. When a phone link becomes ready while engaged (ACC or MADS), build the big model
     and run it in SHADOW while the small model still drives and publishes outputs.
  2. After SHADOW_FRAMES (40 frames = 2.0 s) of clean frames (warm history, no held
     frames, comma not dropping camera frames), hand over silently at the next calm
     window (standstill, or straight with no blinker, steering press, or hard brake).
  3. Any drop or hiccup during shadow abandons cleanly with Jetlink's backoff.
"""
from __future__ import annotations

import math
import os
from pathlib import Path
import time

SHADOW_FRAMES = 40            # 2 s at 20 Hz: history warm and proven
TEST_FLAG = "/dev/shm/apex-test-upgrade"
SETTLE_SHM_PATH = Path("/dev/shm/apex_jetlink_settle")
SETTLE_WINDOW_S = 1.5         # hold locationdTemporaryError / commIssue during shadow start, swap, or abandon
STRAIGHT_DEG = 10.0
MIN_SPEED = 5.0               # m/s; below this only standstill counts as calm
HARD_BRAKE = -1.5             # m/s^2

_sm = None
_cache = (0.0, False)


def mark_shadow_settling() -> None:
  try:
    tmp = Path(f"{SETTLE_SHM_PATH}.{os.getpid()}.tmp")
    tmp.write_text(f"{time.monotonic():.6f}", encoding="utf-8")
    os.replace(tmp, SETTLE_SHM_PATH)
  except OSError:
    pass


def is_shadow_settling(window_s: float = SETTLE_WINDOW_S) -> bool:
  try:
    ts = float(SETTLE_SHM_PATH.read_text(encoding="utf-8").strip())
    age = time.monotonic() - ts
    return -0.5 < age < window_s
  except (OSError, ValueError):
    return False


def test_mode() -> bool:
  return os.path.exists(TEST_FLAG)


def window_ok() -> bool:
  """Non-blocking, cached 0.1 s: is now a calm moment to swap driving model?"""
  global _sm, _cache
  if test_mode():
    return True
  now = time.monotonic()
  if now - _cache[0] < 0.1:
    return _cache[1]
  ok = False
  try:
    if _sm is None:
      import openpilot.cereal.messaging as messaging
      _sm = messaging.SubMaster(["carState"])
    _sm.update(0)
    if _sm.seen["carState"] and _sm.alive["carState"] and _sm.valid["carState"]:
      cs = _sm["carState"]
      v = cs.vEgo
      if math.isfinite(v) and math.isfinite(cs.steeringAngleDeg) and math.isfinite(cs.aEgo):
        standstill = bool(cs.standstill) or v < 0.3
        calm = (
          v > MIN_SPEED
          and abs(cs.steeringAngleDeg) < STRAIGHT_DEG
          and not cs.leftBlinker
          and not cs.rightBlinker
          and not cs.steeringPressed
          and cs.aEgo > HARD_BRAKE
        )
        ok = standstill or calm
  except Exception:
    ok = False
  _cache = (now, ok)
  return ok


def install() -> None:
  """Swap Jetlink's JoiningModelState for ShadowUpgrade (modeld only; idempotent)."""
  from jetlink.openpilot import joining
  from jetlink.openpilot.model_state import SETTLING_FRAMES
  if getattr(joining.JoiningModelState, "_apex", False):
    return
  base = joining.JoiningModelState

  class ShadowUpgrade(base):
    _apex = True

    def __init__(self, *args, **kwargs):
      super().__init__(*args, **kwargs)
      self._shadow = None
      self._shadow_frames = 0

    def _maybe_swap(self):
      if self._shadow is not None:
        return
      if not self._in_control:
        return super()._maybe_swap()
      if self._joined is None or self._small_frames < joining.SMALL_WARMUP_FRAMES:
        return
      with self._lock:
        joined, self._joined = self._joined, None
        if joined is not None:
          self._available = False
      if joined is None:
        return
      client, spec = joined
      try:
        big = self._build(client, spec)
        big.lat_delay = getattr(self._small, "lat_delay", big.lat_delay)
      except Exception:
        self._log.exception("apex/jetlink: could not start shadow big model, staying small")
        with self._lock:
          self._retired = (client, joining.NOT_UP)
        self._back_off()
        return
      self._shadow, self._shadow_frames = big, 0
      mark_shadow_settling()
      self._log.warning("apex/jetlink: big model warming up in shadow while engaged")

    def _abandon(self, why, detail):
      big, self._shadow = self._shadow, None
      self._lags += 1
      self._handed_over()  # forgive dropped frames during abandoned shadow warmup
      mark_shadow_settling()
      with self._lock:
        self._retired = (big, why)
      self._back_off()
      self._log.warning("apex/jetlink: shadow run abandoned after %d frames (%s)", self._shadow_frames, detail)

    def run(self, bufs, transforms, inputs, after_enqueue=None):
      if self._shadow is None or self._active is not self._small:
        return super().run(bufs, transforms, inputs, after_enqueue)
      if self._ask_in_control is not None:
        self.in_control = self._ask_in_control()
      big = self._shadow
      if self._frame_drop_ratio > joining.DROP_LIMIT:
        self._abandon(joining.BEHIND, f"modeld dropped {self._frame_drop_ratio * 100:.2f}% of frames")
        self._small_frames += 1
        return self._small.run(bufs, transforms, inputs, after_enqueue)
      try:
        big.prepare(bufs, transforms, inputs)
        big.send(False)
      except Exception as e:
        self._abandon(joining.LOST, f"send failed: {e}")
        self._small_frames += 1
        return self._small.run(bufs, transforms, inputs, after_enqueue)
      self._small_frames += 1
      result = self._small.run(bufs, transforms, inputs, after_enqueue)
      try:
        big.end(None)
      except Exception as e:
        self._abandon(joining.LOST, f"reply failed: {e}")
        return result
      self._shadow_frames += 1
      if big.held and self._shadow_frames > SETTLING_FRAMES:
        self._abandon(joining.BEHIND, f"held frame {self._shadow_frames}")
        return result
      if self._shadow_frames >= SHADOW_FRAMES and (not self._in_control or window_ok()):
        self._shadow = None
        self._big = big
        self._joined_at = time.monotonic()
        self._handovers += 1
        self._active = big
        mark_shadow_settling()
        self._log.warning("apex/jetlink: big model took over silently after %d shadow frames", self._shadow_frames)
      return result

    def close(self):
      shadow, self._shadow = self._shadow, None
      if shadow is not None:
        try:
          shadow.close()
        except Exception:
          pass
      return super().close()

  joining.JoiningModelState = ShadowUpgrade
