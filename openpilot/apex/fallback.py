"""Keep the peace: when an Apex feature fails, drive on with stock openpilot for the rest of the drive.

Same idea as Jetlink falling back to the small model and the K5 radar falling back to camera leads: a bug in
an add-on must never take a driving process (controlsd, plannerd, card, selfdrived, ui) down with it, because
a dead process is a disengagement. Each Fallback trips on the feature's first exception (or non-finite number),
logs the traceback once, notes it in /dev/shm for the Web UI, and from then on returns the stock value without
calling the feature again. Driving processes restart every drive, which re-arms it.
"""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

SHM_PATH = Path("/dev/shm/apex_fallbacks.json")
KEEP_S = 24 * 3600.0


def record(name: str, error: str, path: Path | None = None) -> None:
  """Note a fallback for the Web UI. Never raises."""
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
    data[name] = {"error": str(error)[:200], "t": now}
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
  out = [{"name": k, "error": str(v.get("error", "")), "t": float(v.get("t", 0.0))}
         for k, v in data.items() if isinstance(v, dict) and now - float(v.get("t", 0.0)) < KEEP_S]
  return sorted(out, key=lambda f: -f["t"])


class Fallback:
  def __init__(self, name: str):
    self.name = name
    self.tripped = False
    self.error = ""

  def run(self, fn, *args, fallback=None, **kwargs):
    """fn(*args, **kwargs), or `fallback` (the stock value) once the feature has failed."""
    if self.tripped:
      return fallback
    try:
      out = fn(*args, **kwargs)
    except Exception as e:
      self.trip(e)
      return fallback
    if isinstance(out, float) and not math.isfinite(out):
      self.trip(ValueError(f"non-finite output {out}"))
      return fallback
    return out

  def trip(self, e: BaseException) -> None:
    if self.tripped:
      return
    self.tripped = True
    self.error = f"{type(e).__name__}: {e}"[:200]
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.error(f"apex fallback: {self.name} failed, stock behavior for the rest of the drive: {self.error}",
                     exc_info=(type(e), e, e.__traceback__))
    except Exception:
      pass
    record(self.name, self.error)
