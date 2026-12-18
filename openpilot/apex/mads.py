"""Apex MADS (Modular Assistive Driving System) state machine + /dev/shm IPC.

Allows independent lateral-only, longitudinal-only, or combined lateral + longitudinal
control without requiring custom cereal capnp structs (zero on-device rebuilds):
  - The LKAS/LFA button is the only thing that turns steering on. It toggles, with ACC on or off, with
    Cruise Main on or off, and with a foot on the brake. Cruise Main and engaging ACC never turn it on.
  - Pressing brake or Cancel disengages longitudinal ONLY; lateral stays active and continues steering
    seamlessly. Turning Cruise Main off turns off both (the panda drops its permission then too).
  - Park turns lateral off, and the button does nothing there.
  - Reverse/Neutral, an open door or a driver-caused EPS cut-out silently pauses lateral and resumes
    cleanly afterwards.
  - A soft fault gets the same 3 s grace as ACC: it clears and steering carries on, or it doesn't and
    lateral disarms. After a hard fault (or an expired soft one) it takes a press to steer again.

The panda holds its own permission (opendbc/safety/modes/hyundai*.h). Every way to arm here must latch there
too, off the same CAN message, or the panda blocks LKAS11 and the EPS faults. The panda also latches on Cruise
Main and on engaging ACC: that only permits steering, it's decided here whether to steer.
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
SOFT_FAULT_GRACE = 300  # frames: selfdrived's SOFT_DISABLE_TIME (3 s) at 100 Hz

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
  parked: bool = False           # In Park and standing still: the Web UI may flash, restart or reboot
  ts: float = 0.0


class MadsController:
  """Runs at 100 Hz in selfdrived (sole writer of /dev/shm/apex_mads)."""

  def __init__(self, CP: car.CarParams):
    self.CP = CP
    self.cfg = load_config()

    self.feature_enabled = bool(self.cfg.get("mads_enabled", True))

    self.lat_armed = False         # User wants lateral steering
    self.refused = False           # LFA was pressed this frame and couldn't arm, say why
    self.soft_timer = 0            # Frames left of a soft fault's grace
    self.enabled = False           # MADS lateral enabled (armed & allowed)
    self.active = False            # MADS lateral active (not silently paused)
    self.paused = False
    self.parked = False
    self._prev_cs = None
    self._prev_main = False
    self._prev_sd_enabled = False
    self._last_write_t = 0.0
    self._last_written: tuple[bool, ...] | None = None
    self.failed = False            # update() raised: stock openpilot steering for the rest of the drive

  def refresh_config(self) -> None:
    """Call only from off-loop config/params thread, never on the 100 Hz hot path."""
    self.cfg = load_config()
    self.feature_enabled = bool(self.cfg.get("mads_enabled", True)) and not self.failed

  def resume(self, steering: bool) -> None:
    """Back from fail_safe. Carry on with exactly what is steering now: stock steers with ACC engaged, so MADS keeps
    that steering armed (ACC engaging latched the panda too); otherwise steering stays off until the LFA button."""
    self.failed = False
    self.feature_enabled = bool(self.cfg.get("mads_enabled", True))
    self.lat_armed = bool(steering) and self.feature_enabled
    self.soft_timer = 0

  def fail_safe(self, main_on: bool, long_enabled: bool) -> None:
    """Keep the peace after a bug in update(): publish MADS as off, so controlsd steers exactly like stock openpilot
    (only with ACC engaged, which the panda allows anyway). Python only ever asks for less than the panda permits."""
    self.failed = True
    self.feature_enabled = False
    self.refused = False
    self._off(main_on, long_enabled)

  def update(self, CS: car.CarState, selfdrive_enabled: bool, selfdrive_active: bool,
             initialized: bool, hard_blocked: bool = False,
             soft_blocked: bool = False, no_entry: bool = False) -> tuple[bool, bool, bool]:
    """Update MADS state. Returns (mads_enabled, mads_active, mads_paused).

    no_entry is for real faults only: nothing that merely keeps ACC from engaging (brake, Main off, speed).
    """
    main_on = bool(CS.cruiseState.available)
    sd_enabled = bool(selfdrive_enabled)
    lfa_pressed = any(be.pressed and be.type == ButtonType.lkas for be in CS.buttonEvents)
    main_falling = self._prev_main and not main_on
    sd_falling = self._prev_sd_enabled and not sd_enabled
    self._prev_main, self._prev_sd_enabled = main_on, sd_enabled
    self.refused = False
    # selfdrived repeats its last carState when card stops sending: that says nothing about the car anymore
    self.parked = bool(CS is not self._prev_cs and CS.gearShifter == GearShifter.park and CS.standstill and CS.canValid and not sd_enabled)
    self._prev_cs = CS

    if not self.feature_enabled or self.CP.passive or not initialized:
      self.refused = lfa_pressed and self.feature_enabled and not self.CP.passive
      return self._off(main_on, sd_enabled)

    # Parked: off, without a word. Steering takes a press again after shifting out
    if CS.gearShifter == GearShifter.park:
      return self._off(main_on, sd_enabled)

    if main_falling:
      self.lat_armed = False

    if lfa_pressed:
      if self.lat_armed:
        self.lat_armed = False
      elif no_entry or hard_blocked or soft_blocked:
        self.refused = True
      else:
        self.lat_armed = True

    # Soft faults: ACC's own timer runs while it's engaged, so don't start a second one when it runs out
    if soft_blocked and self.lat_armed:
      if self.soft_timer == 0:
        self.soft_timer = 1 if sd_falling else SOFT_FAULT_GRACE
      self.soft_timer -= 1
      soft_expired = self.soft_timer == 0
    else:
      self.soft_timer = 0
      soft_expired = False

    if hard_blocked or soft_expired or CS.steerFaultPermanent or not CS.canValid:
      return self._off(main_on, sd_enabled)

    if not self.lat_armed:
      return self._off(main_on, sd_enabled)

    # Silent pause conditions (auto-resume when cleared). selfdrived turns an EPS cut-out the driver didn't cause
    # into a soft fault
    wrong_gear = CS.gearShifter not in (GearShifter.drive, GearShifter.sport, GearShifter.low, GearShifter.eco, GearShifter.manumatic)
    silent_pause = (
      wrong_gear
      or CS.gearShifter == GearShifter.reverse
      or CS.doorOpen
      or CS.brakeHoldActive
      or CS.parkingBrake
      or CS.steerFaultTemporary
    )

    self.enabled = True
    self.paused = bool(silent_pause)
    self.active = not self.paused
    self._publish(main_on, sd_enabled)
    return self.enabled, self.active, self.paused

  def _off(self, main_on: bool, long_enabled: bool) -> tuple[bool, bool, bool]:
    self.lat_armed = False
    self.enabled = False
    self.active = False
    self.paused = False
    self.soft_timer = 0
    self._publish(main_on, long_enabled)
    return False, False, False

  def _publish(self, main_on: bool, long_enabled: bool) -> None:
    now = time.monotonic()
    key = (self.feature_enabled, self.enabled, self.active, self.paused, bool(main_on), self.parked)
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
      parked=self.parked,
    )


def write_mads_state(*, enabled: bool, active: bool, paused: bool,
                     main_on: bool, lat_active: bool | None = None,
                     long_active: bool = False, blinker_paused: bool = False,
                     feature_enabled: bool = True, parked: bool = False) -> None:
  payload = {
    "feature_enabled": bool(feature_enabled),
    "enabled": bool(enabled),
    "active": bool(active),
    "paused": bool(paused),
    "lat_active": bool(active if lat_active is None else lat_active),
    "long_active": bool(long_active),
    "main_on": bool(main_on),
    "blinker_paused": bool(blinker_paused),
    "parked": bool(parked),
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
      parked=bool(d.get("parked", False)),
      ts=ts,
    )
  except (OSError, ValueError, TypeError, AttributeError):  # AttributeError: valid JSON that isn't an object
    return MadsSnapshot()
