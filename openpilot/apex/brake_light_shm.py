"""Apex /dev/shm IPC mirrors for CAN brake light and planner follow distance.

Zero capnp changes: feeds the onroad CAN brake-lamp status dot and the 3D road-projected
follow-distance guide bar directly from card/carstate and longitudinal_planner.
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass
from pathlib import Path

BRAKE_SHM_PATH = Path("/dev/shm/apex_brake")
FOLLOW_SHM_PATH = Path("/dev/shm/apex_follow")

BRAKE_STALE_S = 0.5
FOLLOW_STALE_S = 0.5


class BrakeLightPublisher:
  """Writes actual CAN TCS13.BrakeLight on transition + 5 Hz heartbeat."""

  def __init__(self):
    self._last_val: bool | None = None
    self._last_t = 0.0

  def publish(self, brake_light: bool) -> None:
    now = time.monotonic()
    val = bool(brake_light)
    if val == self._last_val and (now - self._last_t) < 0.2:
      return
    self._last_val = val
    self._last_t = now
    try:
      tmp = Path(f"{BRAKE_SHM_PATH}.{os.getpid()}.tmp")
      tmp.write_text(json.dumps({"on": val, "ts": now}), encoding="utf-8")
      os.replace(tmp, BRAKE_SHM_PATH)
    except OSError:
      pass


def read_brake_light(max_age: float = BRAKE_STALE_S) -> bool | None:
  """Returns True/False if fresh CAN brake-lamp data exists, else None."""
  try:
    d = json.loads(BRAKE_SHM_PATH.read_text(encoding="utf-8"))
    ts = float(d.get("ts", 0.0))
    if time.monotonic() - ts > max_age:
      return None
    return bool(d.get("on", False))
  except (OSError, ValueError, TypeError):
    return None


@dataclass(frozen=True)
class FollowSnapshot:
  valid: bool = False
  desired_dist: float = 0.0
  t_follow: float = 1.60
  has_lead: bool = False
  lead_dist: float = 0.0
  ts: float = 0.0


class FollowPublisher:
  """Writes planner's desired follow distance (m) + lead distance for the 3D follow bar."""

  def __init__(self):
    self._last_t = 0.0

  def publish(self, desired_dist: float, t_follow: float, has_lead: bool, lead_dist: float) -> None:
    now = time.monotonic()
    if (now - self._last_t) < 0.05:
      return
    self._last_t = now
    try:
      tmp = Path(f"{FOLLOW_SHM_PATH}.{os.getpid()}.tmp")
      tmp.write_text(
        json.dumps({
          "desired_dist": round(float(desired_dist), 2),
          "t_follow": round(float(t_follow), 2),
          "has_lead": bool(has_lead),
          "lead_dist": round(float(lead_dist), 2),
          "ts": now,
        }),
        encoding="utf-8",
      )
      os.replace(tmp, FOLLOW_SHM_PATH)
    except OSError:
      pass


def read_follow_state(max_age: float = FOLLOW_STALE_S) -> FollowSnapshot:
  try:
    d = json.loads(FOLLOW_SHM_PATH.read_text(encoding="utf-8"))
    ts = float(d.get("ts", 0.0))
    if time.monotonic() - ts > max_age:
      return FollowSnapshot()
    return FollowSnapshot(
      valid=True,
      desired_dist=float(d.get("desired_dist", 0.0)),
      t_follow=float(d.get("t_follow", 1.60)),
      has_lead=bool(d.get("has_lead", False)),
      lead_dist=float(d.get("lead_dist", 0.0)),
      ts=ts,
    )
  except (OSError, ValueError, TypeError):
    return FollowSnapshot()
