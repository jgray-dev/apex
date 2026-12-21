"""controlsd -> ui: the "should steering come back yet?" window after the blinker, for the onroad resume meter.

Zero capnp changes, same /dev/shm JSON mirror as the brake dot and follow bar. controlsd writes it (20 Hz while the
window is open, 5 Hz heartbeat otherwise), the ui reads it and hides the meter on stale data.
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass
from pathlib import Path

RESUME_SHM_PATH = Path("/dev/shm/apex_lat_resume")
RESUME_STALE_S = 0.3


@dataclass(frozen=True)
class ResumeSnapshot:
  valid: bool = False
  active: bool = False      # the window is open: blinker off, steering still paused
  fill: float = 0.0         # 0..1, full = steering is back
  conf: float = 0.0         # the model's part of it
  resumed_at: float = 0.0   # time.monotonic() steering came back (0: not this blinker)
  ts: float = 0.0


class ResumePublisher:
  def __init__(self, path: Path | None = None):
    self.path = path or RESUME_SHM_PATH
    self._last_t = 0.0
    self._last_active = None
    self._last_resumed = None

  def publish(self, active: bool, fill: float, conf: float, resumed_at: float | None) -> None:
    now = time.monotonic()
    active = bool(active)
    resumed = float(resumed_at or 0.0)
    changed = active != self._last_active or resumed != self._last_resumed
    if not changed and now - self._last_t < (0.05 if active else 0.2):
      return
    self._last_t, self._last_active, self._last_resumed = now, active, resumed
    try:
      tmp = Path(f"{self.path}.{os.getpid()}.tmp")
      tmp.write_text(json.dumps({"active": active, "fill": round(float(fill), 3), "conf": round(float(conf), 3),
                                 "resumed_at": resumed, "ts": now}), encoding="utf-8")
      os.replace(tmp, self.path)
    except OSError:
      pass


def read_resume(path: Path | None = None, max_age: float = RESUME_STALE_S) -> ResumeSnapshot:
  try:
    d = json.loads((path or RESUME_SHM_PATH).read_text(encoding="utf-8"))
    ts = float(d.get("ts", 0.0))
    if time.monotonic() - ts > max_age:
      return ResumeSnapshot()
    return ResumeSnapshot(True, bool(d.get("active", False)), min(1.0, max(0.0, float(d.get("fill", 0.0)))),
                          min(1.0, max(0.0, float(d.get("conf", 0.0)))), float(d.get("resumed_at", 0.0)), ts)
  except (OSError, ValueError, TypeError, AttributeError):
    return ResumeSnapshot()
