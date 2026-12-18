"""Revive processes that crash mid-drive, so a crash costs one disengagement instead of the rest of the drive.

Stock manager never restarts a process that died: its old Process object stays, start() returns early, and it
stays dead until the next drive (or the next boot, for always-on daemons like the Web UI). Only processes that
are safe to start again with the car running are listed. Not card (it re-runs the car interface init and the
K5 radar knockout over UDS with the ignition on, which can latch a cruise fault), not pandad (panda and safety),
not camerad/sensord/loggerd (hardware). selfdrived is safe: the panda's MADS latch is never a toggle, so a fresh
MadsController (steering off until the LFA button) can only ask for less than the panda allows.

Waits 1, 2, 5, 10, then 30 s between tries; a minute of clean running resets that. A revived process sees
APEX_REVIVED in its environment (modeld uses it to never ask for an onroad cycle).
"""
from __future__ import annotations

import time

REVIVE = frozenset({
  # driving: each takes its state from messages and params, and starts disengaged
  "controlsd", "plannerd", "radard", "selfdrived", "modeld", "dmonitoringd",
  # driver-facing: the screen and the alert sounds
  "ui", "soundd",
  # Apex daemons (ignored by selfdrived, but the Web UI, maps and uploads should come back too)
  "apex_web", "apex_mapd", "apex_auto_updater", "apex_drive_upload",
})
BACKOFF_S = (1.0, 2.0, 5.0, 10.0, 30.0)
HEALTHY_S = 60.0
ENV_FLAG = "APEX_REVIVED"


def _log(msg: str) -> None:
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event("apex.revive", msg=msg, error=True)
  except Exception:
    pass


def _note(name: str, error: str, back: bool) -> None:
  try:
    from openpilot.apex.fallback import record
    record(f"{name} process", error, back=back)
  except Exception:
    pass


class Reviver:
  def __init__(self, names=REVIVE, clock=time.monotonic):
    self.names = frozenset(names)
    self.clock = clock
    self.state: dict[str, dict] = {}

  def check(self, p) -> bool:
    """Call for a process that should be running, right before p.start(). True if it had died and was cleared
    for start() to launch it again now."""
    if p.name not in self.names:
      return False
    proc = getattr(p, "proc", None)
    if proc is None or getattr(p, "shutting_down", False):
      self.state.pop(p.name, None)  # stopped on purpose (or never started): start() handles it as stock
      return False
    now = self.clock()
    st = self.state.setdefault(p.name, {"deaths": 0, "due": None, "up_t": now})
    if proc.exitcode is None:  # running
      if st["deaths"] and now - st["up_t"] >= HEALTHY_S:
        st["deaths"] = 0
      return False
    if st["due"] is None:  # just noticed it died
      if now - st["up_t"] >= HEALTHY_S:
        st["deaths"] = 0
      wait = BACKOFF_S[min(st["deaths"], len(BACKOFF_S) - 1)]
      st["deaths"] += 1
      st["due"] = now + wait
      _log(f"{p.name} exited with {proc.exitcode}, starting it again in {wait:.0f} s (crash {st['deaths']})")
      _note(p.name, f"crashed (exit {proc.exitcode}), restarting", back=False)
      return False
    if now < st["due"]:
      return False
    st["due"] = None
    st["up_t"] = now
    p.stop(block=False)  # the process already exited: this only reaps it and clears p.proc
    if getattr(p, "proc", None) is not None:
      return False
    _note(p.name, "", back=True)
    return True
