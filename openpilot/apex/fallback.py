"""Keep the peace: when an Apex feature fails, drive on with stock openpilot, then bring the feature back.

Same idea as Jetlink falling back to the small model and the K5 radar falling back to camera leads: a bug in
an add-on must never take a driving process (controlsd, plannerd, card, selfdrived, ui, modeld) down with it,
because a dead process is a disengagement. On the feature's exception (or non-finite number) a Fallback returns
the stock value instead and waits (2 s, then 5, 15, 30, 60 s between tries). Each try first calls `on_resume`,
which puts the feature's state back in line with what stock was doing, so it picks up smoothly. Once it has
run cleanly for a minute the wait starts over at 2 s. Every failure and every return is logged and noted in
/dev/shm for the Web UI.
"""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

SHM_PATH = Path("/dev/shm/apex_fallbacks.json")
KEEP_S = 24 * 3600.0
RETRY_S = (2.0, 5.0, 15.0, 30.0, 60.0)  # wait before each try back
HEALTHY_S = 60.0                        # clean running that resets the wait to the first step


def record(name: str, error: str, back: bool = False, path: Path | None = None) -> None:
  """Note a fallback (or its return) for the Web UI. Never raises."""
  path = path or SHM_PATH
  try:
    try:
      data = json.loads(path.read_text(encoding="utf-8"))
      if not isinstance(data, dict):
        data = {}
    except (OSError, ValueError):
      data = {}
    now = time.time()
    data = {k: v for k, v in data.items() if isinstance(v, dict) and now - float(v.get("t", 0.0)) < KEEP_S}
    prev = data.get(name, {})
    if back:
      data[name] = {**prev, "error": prev.get("error", str(error)[:200]), "t": prev.get("t", now), "back": True, "back_t": now}
    else:
      data[name] = {"error": str(error)[:200], "t": now, "back": False, "back_t": 0.0, "count": int(prev.get("count", 0)) + 1}
    tmp = Path(f"{path}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps(data), encoding="utf-8")
    os.replace(tmp, path)
  except Exception:
    pass


def read_fallbacks(path: Path | None = None) -> list[dict]:
  """Fallbacks from the last 24 h, newest first."""
  path = path or SHM_PATH
  try:
    data = json.loads(path.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return []
  if not isinstance(data, dict):
    return []
  now = time.time()
  out = []
  for k, v in data.items():
    if not isinstance(v, dict) or now - float(v.get("t", 0.0)) >= KEEP_S:
      continue
    out.append({"name": k, "error": str(v.get("error", "")), "t": float(v.get("t", 0.0)),
                "back": bool(v.get("back", False)), "back_t": float(v.get("back_t", 0.0)), "count": int(v.get("count", 1))})
  return sorted(out, key=lambda f: -f["t"])


def _log(msg: str, e: BaseException | None = None) -> None:
  try:
    from openpilot.common.swaglog import cloudlog
    if e is None:
      cloudlog.warning(msg)
    else:
      cloudlog.error(msg, exc_info=(type(e), e, e.__traceback__))
  except Exception:
    pass


class Fallback:
  def __init__(self, name: str, on_resume=None, clock=time.monotonic):
    self.name = name
    self.on_resume = on_resume
    self.clock = clock
    self.tripped = False
    self.error = ""
    self.failures = 0
    self._retry_at = 0.0
    self._ok_since = 0.0

  def ready(self) -> bool:
    """True when the feature should run this frame: healthy, or its wait is over (then on_resume runs first)."""
    if not self.tripped:
      return True
    if self.clock() < self._retry_at:
      return False
    if self.on_resume is not None:
      try:
        self.on_resume()
      except Exception as e:
        self.trip(e)
        return False
    return True

  def ok(self) -> None:
    """The feature ran cleanly this frame."""
    now = self.clock()
    if self.tripped:
      self.tripped = False
      self._ok_since = now
      _log(f"apex fallback: {self.name} is back")
      record(self.name, self.error, back=True)
    elif self.failures and now - self._ok_since >= HEALTHY_S:
      self.failures = 0

  def trip(self, e: BaseException) -> None:
    now = self.clock()
    self.failures += 1
    wait = RETRY_S[min(self.failures, len(RETRY_S)) - 1]
    self._retry_at = now + wait
    self.tripped = True
    self.error = f"{type(e).__name__}: {e}"[:200]
    _log(f"apex fallback: {self.name} failed, stock behavior, trying again in {wait:.0f} s: {self.error}", e)
    record(self.name, self.error)

  def run(self, fn, *args, fallback=None, **kwargs):
    """fn(*args, **kwargs), or `fallback` (the stock value) while the feature is down."""
    if not self.ready():
      return fallback
    try:
      out = fn(*args, **kwargs)
    except Exception as e:
      self.trip(e)
      return fallback
    if isinstance(out, float) and not math.isfinite(out):
      self.trip(ValueError(f"non-finite output {out}"))
      return fallback
    self.ok()
    return out
