"""Apex post-blinker lateral pause with Funnypilot ModelSettle consistency handover.

Pauses lateral when a single blinker turns on below the configured speed threshold and
keeps steering OFF after the blinker turns off until ModelSettle confirms overlapping model plans
have agreed with each other and with the wheel for 0.5 s (that can start before the blinker goes off),
1.5 s after the last flash at most. controlsd then ramps torque back up over 1.5 s. The wait is shown on the
onroad resume meter (resume_* below, apex/lateral/resume_shm.py), from the same values it releases on.
"""
from __future__ import annotations

import math
import time

from opendbc.car.structs import car
from openpilot.apex import load_config
from openpilot.apex.lateral.model_settle import ModelSettle
from openpilot.common.constants import CV

# CarState holds the blinker on for 0.5 s past the last flash (Hyundai carstate, to bridge the flashing),
# so 1.0 s after it reads off is 1.5 s after the driver sees the last flash
FALLBACK_SECONDS = 1.0


class BlinkerPauseLateral:
  def __init__(self) -> None:
    self._last_cfg_t = 0.0
    self.enabled = True
    self.min_speed_ms = 45.0 * CV.MPH_TO_MS
    self.reengage_delay = 0.0
    self.refresh_config(force=True)

    self.blinker_off_timer = 0.0
    self._blinker_was_on = False
    self._off_since: float | None = None
    self._last_time: float | None = None
    self.release_reason = ""
    self.model_settle = ModelSettle()
    self._clear_resume()

  def _clear_resume(self) -> None:
    # the "should steering come back yet?" window after the blinker, for the UI meter (apex/lateral/resume_shm.py)
    self.resume_active = False
    self.resume_fill = 0.0      # what the meter shows: the larger of the two below, full = steering is back
    self.resume_conf = 0.0      # how settled the model is (ModelSettle.progress)
    self.resume_time = 0.0      # how far into the wait it is (full = the timeout)
    self.resumed_at: float | None = None

  def refresh_config(self, force: bool = False) -> None:
    now = time.monotonic()
    if not force and (now - self._last_cfg_t) < 2.0:
      return
    self._last_cfg_t = now
    cfg = load_config()
    self.enabled = bool(cfg.get("blinker_pause_lateral", True))
    # 1.1.11: one setting with lane changes, so a blinker means one thing at every speed (the old 60 mph
    # `blinker_min_speed_mph` left in a device's config.json is no longer read)
    self.min_speed_ms = float(cfg.get("lane_change_min_mph", 45.0)) * CV.MPH_TO_MS
    self.reengage_delay = max(0.0, float(cfg.get("blinker_reengage_delay_s", 0.0)))

  def reset(self) -> None:
    self._blinker_was_on = False
    self._off_since = None
    self._last_time = None
    self.blinker_off_timer = 0.0
    self.release_reason = ""
    self.model_settle.reset()
    self._clear_resume()

  def _watch_model(self, CS, model_state) -> bool | None:
    """Feeds ModelSettle. True once the model has agreed with itself and the wheel long enough, None if it is unusable."""
    state = dict(model_state, speed=CS.vEgo, delay=self.reengage_delay)
    if not self.model_settle.available(**state):
      self.model_settle.reset()
      return None
    return self.model_settle.update(**state)

  def update(self, CS: car.CarState, lane_changing: bool = False, **model_state) -> bool:
    """Returns True while lateral should stay paused. A lane change that slows below the threshold is finished first."""
    if not self.enabled:
      self.reset()
      return False

    one_blinker = bool(CS.leftBlinker) != bool(CS.rightBlinker)
    paused_condition = one_blinker and CS.vEgo < self.min_speed_ms
    if paused_condition and (self._blinker_was_on or not lane_changing):
      self._blinker_was_on = True
      self.release_reason = ""
    if not self._blinker_was_on:
      return False

    if CS.leftBlinker or CS.rightBlinker:
      self._off_since = None
      self._last_time = None
      self.blinker_off_timer = 0.0
      self._watch_model(CS, model_state)  # the turn may be over before the blinker is: that agreement counts
      self.resume_active = False
      return True

    now = model_state.get("now")
    if not isinstance(now, (int, float)) or not math.isfinite(now):
      self._off_since = None
      self._last_time = None
      self.model_settle.reset()
      return True

    if self._last_time is not None and now < self._last_time:
      self._off_since = None
      self.model_settle.reset()
    if self._off_since is None:
      self._off_since = now
    self._last_time = now
    self.blinker_off_timer = now - self._off_since

    settled = self._watch_model(CS, model_state)
    wait_s = max(FALLBACK_SECONDS, self.reengage_delay)
    self.resume_active = True
    self.resume_time = min(1.0, max(0.0, self.blinker_off_timer / wait_s))
    self.resume_conf = self.model_settle.progress
    if self.blinker_off_timer < self.reengage_delay - 1e-9:
      self.resume_conf = min(self.resume_conf, 0.99)  # settled, but the driver's delay isn't up yet
    if settled is None:  # no usable model: stay off, the timeout does not cover that
      self.resume_conf = 0.0
      self.resume_time = min(self.resume_time, 0.99)
      self.resume_fill = self.resume_time
      return True

    early = settled and self.blinker_off_timer >= self.reengage_delay - 1e-9
    fallback = self.blinker_off_timer >= wait_s - 1e-9
    self.resume_fill = max(self.resume_conf, self.resume_time)
    if early or fallback:
      self._blinker_was_on = False
      self.release_reason = "model" if early else "timeout"
      self.model_settle.reset()
      self.resume_active = False
      self.resume_fill = 1.0
      self.resumed_at = now
    return self._blinker_was_on
