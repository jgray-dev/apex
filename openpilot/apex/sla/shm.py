"""Apex /dev/shm atomic monotonic-stamped IPC for OSM speed limits and SLA state.

Zero capnp changes. Both channels carry writer time.monotonic() and reject stale/future/NaN
snapshots so a wedged publisher can never fight driver cruise inputs.
"""
from __future__ import annotations

import json
import math
import os
import time
from dataclasses import dataclass
from pathlib import Path

MAP_SHM_PATH = Path("/dev/shm/apex_map")
SLA_SHM_PATH = Path("/dev/shm/apex_sla")

MAP_STALE_S = 2.0   # mapd updates at 1 Hz; tolerates one dropped tick
SLA_STALE_S = 0.5   # plannerd writes at 20 Hz; 10 missed ticks -> safe inactive default


@dataclass(frozen=True)
class MapSpeedSnapshot:
  valid: bool = False
  speed_limit: float = 0.0          # m/s
  next_speed_limit: float = 0.0     # m/s
  next_distance: float = 0.0        # m
  road_name: str = ""
  ts: float = 0.0


@dataclass(frozen=True)
class SlaSnapshot:
  valid: bool = False
  state: str = "disabled"           # disabled | inactive | preActive | active | adapting
  v_cruise_target: float = 0.0      # m/s (0 = no active ramp request)
  gas_gate: bool = False
  speed_limit: float = 0.0          # m/s (current resolved limit)
  next_limit: float = 0.0           # m/s (upcoming limit)
  next_distance: float = 0.0        # m
  ratio: float = 0.0                # dynamic % offset ratio (-0.5..+0.5)
  req_plus: bool = False            # preActive arrow pointing UP
  req_minus: bool = False           # preActive arrow pointing DOWN
  ts: float = 0.0


def _atomic_write(path: Path, payload: dict) -> None:
  try:
    tmp = Path(f"{path}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps(payload), encoding="utf-8")
    os.replace(tmp, path)
  except OSError:
    pass


def write_map_speed(*, valid: bool, speed_limit: float, next_speed_limit: float,
                    next_distance: float, road_name: str = "") -> None:
  _atomic_write(MAP_SHM_PATH, {
    "valid": bool(valid),
    "speed_limit": float(speed_limit) if math.isfinite(speed_limit) and speed_limit > 0.0 else 0.0,
    "next_speed_limit": float(next_speed_limit) if math.isfinite(next_speed_limit) and next_speed_limit > 0.0 else 0.0,
    "next_distance": float(next_distance) if math.isfinite(next_distance) and next_distance >= 0.0 else 0.0,
    "road_name": str(road_name or "")[:80],
    "ts": time.monotonic(),
  })


def read_map_speed(max_age: float = MAP_STALE_S) -> MapSpeedSnapshot:
  try:
    d = json.loads(MAP_SHM_PATH.read_text(encoding="utf-8"))
    ts = float(d.get("ts", 0.0))
    age = time.monotonic() - ts
    if not (-1.0 < age <= max_age):
      return MapSpeedSnapshot()
    return MapSpeedSnapshot(
      valid=bool(d.get("valid", False)),
      speed_limit=max(0.0, float(d.get("speed_limit", 0.0))),
      next_speed_limit=max(0.0, float(d.get("next_speed_limit", 0.0))),
      next_distance=max(0.0, float(d.get("next_distance", 0.0))),
      road_name=str(d.get("road_name", "")),
      ts=ts,
    )
  except (OSError, ValueError, TypeError):
    return MapSpeedSnapshot()


def write_sla_state(*, state: str, v_cruise_target: float, gas_gate: bool,
                    speed_limit: float, next_limit: float, next_distance: float,
                    ratio: float, req_plus: bool, req_minus: bool) -> None:
  _atomic_write(SLA_SHM_PATH, {
    "state": str(state),
    "v_cruise_target": float(v_cruise_target) if math.isfinite(v_cruise_target) and v_cruise_target > 0.0 else 0.0,
    "gas_gate": bool(gas_gate),
    "speed_limit": float(speed_limit) if math.isfinite(speed_limit) and speed_limit > 0.0 else 0.0,
    "next_limit": float(next_limit) if math.isfinite(next_limit) and next_limit > 0.0 else 0.0,
    "next_distance": float(next_distance) if math.isfinite(next_distance) and next_distance >= 0.0 else 0.0,
    "ratio": float(ratio) if math.isfinite(ratio) else 0.0,
    "req_plus": bool(req_plus),
    "req_minus": bool(req_minus),
    "ts": time.monotonic(),
  })


def read_sla_state(max_age: float = SLA_STALE_S) -> SlaSnapshot:
  try:
    d = json.loads(SLA_SHM_PATH.read_text(encoding="utf-8"))
    ts = float(d.get("ts", 0.0))
    age = time.monotonic() - ts
    if not (-1.0 < age <= max_age):
      return SlaSnapshot()
    target = float(d.get("v_cruise_target", 0.0))
    if not math.isfinite(target) or target < 0.0:
      target = 0.0
    return SlaSnapshot(
      valid=True,
      state=str(d.get("state", "disabled")),
      v_cruise_target=target,
      gas_gate=bool(d.get("gas_gate", False)),
      speed_limit=max(0.0, float(d.get("speed_limit", 0.0))),
      next_limit=max(0.0, float(d.get("next_limit", 0.0))),
      next_distance=max(0.0, float(d.get("next_distance", 0.0))),
      ratio=float(d.get("ratio", 0.0)),
      req_plus=bool(d.get("req_plus", False)),
      req_minus=bool(d.get("req_minus", False)),
      ts=ts,
    )
  except (OSError, ValueError, TypeError):
    return SlaSnapshot()
