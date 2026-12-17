"""Automatic lane changes: the blinker alone starts one after a short wait, if the blind spot is clear.

Works like sunnypilot's 0.5 s timer with its blind spot delay. It only decides when openpilot's own lane change starts
(selfdrive/controls/lib/desire_helper.py), nudging the wheel still starts one too. One per blinker use.
"""
from __future__ import annotations

from openpilot.common.realtime import DT_MDL

BLINKER_WAIT = 0.5     # s from blinker to lane change
BLINDSPOT_WAIT = 1.0   # s the blind spot has to stay clear after a car was in it


def has_blindspot_monitor(CP) -> bool:
  """Without the sensors the blind spot always reads clear, so there must be no automatic lane changes."""
  if CP.brand != "hyundai":
    return False
  from opendbc.car.hyundai.values import HyundaiFlags
  return bool(CP.flags & HyundaiFlags.HAS_BSM)


class AutoLaneChange:
  def __init__(self, available: bool = False):
    self.available = available
    self.allowed = False
    self.wait = BLINKER_WAIT
    self.direction = None

  def start(self, direction, fresh_blinker: bool) -> None:
    """fresh_blinker: it came on while steering was already active. Turning steering on with the blinker on is no request."""
    self.allowed = self.available and fresh_blinker
    self.wait = BLINKER_WAIT
    self.direction = direction

  def stop(self) -> None:
    """Done with this blinker: another change takes a nudge, or the blinker again."""
    self.allowed = False

  def update(self, direction, blindspot: bool, brake_pressed: bool, steering_against: bool) -> bool:
    """Called every model frame while waiting to change lanes. True when it should start."""
    if direction != self.direction:  # straight from one side to the other
      self.start(direction, True)
    if brake_pressed:
      self.allowed = False
    if blindspot:
      self.wait = BLINDSPOT_WAIT
    elif steering_against:
      self.wait = max(self.wait, BLINKER_WAIT)
    else:
      self.wait -= DT_MDL
    return self.allowed and not blindspot and not steering_against and self.wait < DT_MDL / 2
