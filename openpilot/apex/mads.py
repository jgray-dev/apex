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
  feature_enabled: bool = True   # False when user disabled MADS in config.json -> fall back to stock
  enabled: bool = False          # MADS lateral armed (user wants lateral)
  active: bool = False           # MADS lateral actively commanding steering
  paused: bool = False           # Silently paused (wrong gear, door, brake hold, park brake)
  lat_active: bool = False       # Lateral desired active from selfdrived
  long_active: bool = False      # Longitudinal enabled from selfdrived
  main_on: bool = False          # Cruise Main available / healthy
  blinker_paused: bool = False   # Reserved
  ts: float = 0.0


class MadsController:
  """Runs at 100 Hz in selfdrived (sole writer of /dev/shm/apex_mads)."""

  def __init__(self, CP: car.CarParams):
    self.CP = CP
    self.op_long = bool(getattr(CP, "openpilotLongitudinalControl", False))
    self.cfg = load_config()

    self.feature_enabled = bool(self.cfg.get("mads_enabled", True))
    self.main_enables_lat = bool(self.cfg.get("mads_main_enables_lat", True))

    self.lat_armed = False         # User wants lateral steering
    self.lat_user_off = False      # User explicitly toggled LKAS/Main OFF
    self._panda_lat = False        # Panda has latched lateral permission (Main or SET/RES seen)
    self.enabled = False           # MADS lateral enabled (armed & allowed)
    self.active = False            # MADS lateral active (not silently paused)
    self.paused = False
    self._prev_main = False
    self._prev_sd_enabled = False
    self._last_write_t = 0.0
    self._last_written: tuple[bool, bool, bool, bool, bool] | None = None

  def refresh_config(self) -> None:
    """Call only from off-loop config/params thread, never on the 100 Hz hot path."""
    self.cfg = load_config()
    self.feature_enabled = bool(self.cfg.get("mads_enabled", True))
    self.main_enables_lat = bool(self.cfg.get("mads_main_enables_lat", True))

  def update(self, CS: car.CarState, selfdrive_enabled: bool, selfdrive_active: bool,
             initialized: bool, hard_blocked: bool = False,
             soft_blocked: bool = False, no_entry: bool = False) -> tuple[bool, bool, bool]:
    """Update MADS state. Returns (mads_enabled, mads_active, mads_paused)."""
    if not self.feature_enabled or self.CP.passive or not initialized:
      self.lat_armed = False
      self.lat_user_off = False
      self._panda_lat = False
      self.enabled = False
      self.active = False
      self.paused = False
      self._prev_main = bool(CS.cruiseState.available)
      self._prev_sd_enabled = bool(selfdrive_enabled)
      self._publish(CS.cruiseState.available, selfdrive_enabled)
      return False, False, False

    main_on = bool(CS.cruiseState.available)
    prev_armed = self.lat_armed

    # Explicit button toggles: on OP-long, Panda only latches lateral permission on Main or SET/RES
    # (never on 0x391 LFA alone), so only let LFA arm Python once Panda has latched (_panda_lat).
    for be in CS.buttonEvents:
      if not be.pressed or not main_on:
        continue
      if self.op_long and be.type == ButtonType.mainCruise:
        self._panda_lat = True
      if be.type == ButtonType.lkas or (self.op_long and be.type == ButtonType.mainCruise):
        if self.lat_armed:
          self.lat_armed = False
          self.lat_user_off = True
        elif not no_entry and (not self.op_long or be.type == ButtonType.mainCruise or self._panda_lat):
          self.lat_armed = True
          self.lat_user_off = False

    if main_on:
      if not self.op_long and not self._prev_main:
        self.lat_user_off = False
      if not self.op_long and self.main_enables_lat and not self.lat_user_off and not no_entry:
        # Stock-SCC: arm lateral whenever MainMode_ACC is ON (even if it was already ON during Park/NO_ENTRY)
        self.lat_armed = True
        self._panda_lat = True
      elif selfdrive_enabled and not self._prev_sd_enabled and not self.lat_user_off and not no_entry:
        # Engaging ACC (SET/RES) also arms lateral unless user explicitly toggled it off
        self.lat_armed = True
        self._panda_lat = True
    else:
      self.lat_armed = False
      self.lat_user_off = False
      self._panda_lat = False

    # Refuse new arming while a NO_ENTRY condition is present
    if no_entry and not prev_armed and self.lat_armed:
      self.lat_armed = False

    self._prev_main = main_on
    self._prev_sd_enabled = bool(selfdrive_enabled)

    # Hard & soft faults immediately disengage AND disarm lateral (never auto-resume when fault clears)
    if hard_blocked or soft_blocked or CS.steerFaultPermanent or CS.steerFaultTemporary or not CS.canValid:
      self.lat_armed = False
      self.lat_user_off = True
      if hard_blocked or not CS.canValid:
        self._panda_lat = False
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

    # Silent pause conditions (auto-resume when cleared): wrong gear, reverse, door open, brake hold, park brake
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
    key = (self.feature_enabled, self.enabled, self.active, self.paused, bool(main_on))
    if key == self._last_written and (now - self._last_write_t) < 0.05:
      return
    self._last_written = key
    self._last_write_t = now
    write_mads_state(
      feature_enabled=self.feature_enabled,
      enabled=self.enabled,
      active=self.active,
      paused=self.paused,
      main_on=bool(main_on),
      long_active=bool(long_enabled),
    )


def write_mads_state(*, enabled: bool, active: bool, paused: bool,
                     main_on: bool, lat_active: bool | None = None,
                     long_active: bool = False, blinker_paused: bool = False,
                     feature_enabled: bool = True) -> None:
  payload = {
    "feature_enabled": bool(feature_enabled),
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
      feature_enabled=bool(d.get("feature_enabled", True)),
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
