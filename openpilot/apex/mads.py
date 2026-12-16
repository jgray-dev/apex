"""Apex MADS (Modular Assistive Driving System) state machine + /dev/shm IPC.

Allows independent lateral-only, longitudinal-only, or combined lateral + longitudinal
control without requiring custom cereal capnp structs (zero on-device rebuilds):
  - Cruise Main ON arms MADS lateral (unless user explicitly toggled LKAS/LFA button OFF).
  - Pressing brake, Cancel, or turning cruise off disengages longitudinal ONLY; lateral
    stays active and continues steering seamlessly.
  - Pressing LKAS/LFA button toggles lateral independently while longitudinal stays active
    (or while driving manually).
  - Reverse/Park/Neutral or standstill door-open silently pauses lateral and resumes cleanly
    once back in Drive with doors closed.
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass
from pathlib import Path

from opendbc.car.structs import car
from openpilot.apex import load_config

MADS_SHM_PATH = Path("/dev/shm/apex_mads")
MADS_STALE_S = 0.5

ButtonType = car.CarState.ButtonEvent.Type
GearShifter = car.CarState.GearShifter


@dataclass(frozen=True)
class MadsSnapshot:
  enabled: bool = False          # MADS lateral armed (user wants lateral)
  active: bool = False           # MADS lateral actively commanding steering
  paused: bool = False           # Silently paused (wrong gear, blinker settle, low speed, etc.)
  lat_active: bool = False       # Final lateral actuator active
  long_active: bool = False      # Final longitudinal actuator active
  main_on: bool = False          # Cruise Main available
  blinker_paused: bool = False   # Paused by blinker / ModelSettle
  ts: float = 0.0


class MadsController:
  """Runs at 100 Hz in selfdrived to manage independent lateral engagement."""

  def __init__(self, CP: car.CarParams):
    self.CP = CP
    self.cfg = load_config()
    self._last_cfg_t = time.monotonic()

    self.feature_enabled = bool(self.cfg.get("mads_enabled", True))
    self.main_enables_lat = bool(self.cfg.get("mads_main_enables_lat", True))

    self.lat_armed = False         # User wants lateral steering
    self.lat_user_off = False      # User explicitly toggled LKAS button OFF while Main is on
    self.enabled = False           # MADS lateral enabled (armed & allowed)
    self.active = False            # MADS lateral active (not silently paused)
    self.paused = False
    self._prev_main = False
    self._last_write_t = 0.0
    self._last_written: tuple[bool, bool, bool, bool] | None = None

  def refresh_config(self) -> None:
    now = time.monotonic()
    if now - self._last_cfg_t < 2.0:
      return
    self._last_cfg_t = now
    self.cfg = load_config()
    self.feature_enabled = bool(self.cfg.get("mads_enabled", True))
    self.main_enables_lat = bool(self.cfg.get("mads_main_enables_lat", True))

  def update(self, CS: car.CarState, selfdrive_enabled: bool, selfdrive_active: bool,
             initialized: bool, hard_blocked: bool = False) -> tuple[bool, bool, bool]:
    """Update MADS state. Returns (mads_enabled, mads_active, mads_paused)."""
    self.refresh_config()

    if not self.feature_enabled or self.CP.passive or not initialized:
      self.lat_armed = False
      self.lat_user_off = False
      self.enabled = False
      self.active = False
      self.paused = False
      self._publish(CS.cruiseState.available, selfdrive_enabled)
      return False, False, False

    main_on = bool(CS.cruiseState.available)

    # LKAS / LFA button toggles lateral independently
    for be in CS.buttonEvents:
      if be.type == ButtonType.lkas and be.pressed and main_on:
        if self.lat_armed:
          self.lat_armed = False
          self.lat_user_off = True
        else:
          self.lat_armed = True
          self.lat_user_off = False

    # Rising edge of Main arms lateral (if configured); Main OFF disarms lateral
    if main_on:
      if not self._prev_main and self.main_enables_lat:
        self.lat_armed = True
        self.lat_user_off = False
      elif selfdrive_enabled and not self.lat_user_off:
        # Engaging ACC also enables lateral unless user explicitly toggled LKAS off
        self.lat_armed = True
    else:
      self.lat_armed = False
      self.lat_user_off = False

    self._prev_main = main_on

    # Hard blockers disengage lateral immediately
    if hard_blocked or CS.steerFaultPermanent or CS.steerFaultTemporary or not CS.canValid:
      self.enabled = False
      self.active = False
      self.paused = False
      self._publish(main_on, selfdrive_enabled)
      return False, False, False

    if not self.lat_armed:
      self.enabled = False
      self.active = False
      self.paused = False
      self._publish(main_on, selfdrive_enabled)
      return False, False, False

    # Silent pause conditions (auto-resume when cleared): wrong gear, reverse, door at standstill, brake hold, park brake
    wrong_gear = CS.gearShifter not in (GearShifter.drive, GearShifter.sport, GearShifter.low, GearShifter.eco, GearShifter.manumatic)
    silent_pause = (
      wrong_gear
      or CS.gearShifter == GearShifter.reverse
      or CS.doorOpen
      or CS.brakeHoldActive
      or CS.parkingBrake
    )

    self.enabled = True
    self.paused = bool(silent_pause)
    self.active = not self.paused
    self._publish(main_on, selfdrive_enabled)
    return self.enabled, self.active, self.paused

  def _publish(self, main_on: bool, long_enabled: bool) -> None:
    now = time.monotonic()
    key = (self.enabled, self.active, self.paused, bool(main_on))
    if key == self._last_written and (now - self._last_write_t) < 0.05:
      return
    self._last_written = key
    self._last_write_t = now
    write_mads_state(
      enabled=self.enabled,
      active=self.active,
      paused=self.paused,
      main_on=bool(main_on),
      long_active=bool(long_enabled),
    )


def write_mads_state(*, enabled: bool, active: bool, paused: bool,
                     main_on: bool, lat_active: bool | None = None,
                     long_active: bool = False, blinker_paused: bool = False) -> None:
  payload = {
    "enabled": bool(enabled),
    "active": bool(active),
    "paused": bool(paused),
    "lat_active": bool(active if lat_active is None else lat_active),
    "long_active": bool(long_active),
    "main_on": bool(main_on),
    "blinker_paused": bool(blinker_paused),
    "ts": time.monotonic(),
  }
  try:
    tmp = Path(f"{MADS_SHM_PATH}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps(payload), encoding="utf-8")
    os.replace(tmp, MADS_SHM_PATH)
  except OSError:
    pass


def read_mads_state(max_age: float = MADS_STALE_S) -> MadsSnapshot:
  try:
    raw = MADS_SHM_PATH.read_text(encoding="utf-8")
    d = json.loads(raw)
    ts = float(d.get("ts", 0.0))
    if time.monotonic() - ts > max_age:
      return MadsSnapshot()
    return MadsSnapshot(
      enabled=bool(d.get("enabled", False)),
      active=bool(d.get("active", False)),
      paused=bool(d.get("paused", False)),
      lat_active=bool(d.get("lat_active", False)),
      long_active=bool(d.get("long_active", False)),
      main_on=bool(d.get("main_on", False)),
      blinker_paused=bool(d.get("blinker_paused", False)),
      ts=ts,
    )
  except (OSError, ValueError, TypeError):
    return MadsSnapshot()
