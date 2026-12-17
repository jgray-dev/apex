"""Apex post-blinker lateral pause with Funnypilot ModelSettle consistency handover.

Pauses lateral when a single blinker turns on below the configured speed threshold and
keeps steering OFF after the blinker turns off until ModelSettle confirms overlapping
model plans have agreed with each other and with the wheel for 1.0 s. A 5 s timeout stops it staying off forever.
"""
from __future__ import annotations

import math
import time

from opendbc.car.structs import car
from openpilot.apex import load_config
from openpilot.apex.lateral.model_settle import MIN_SETTLE_SECONDS, ModelSettle
from openpilot.common.constants import CV

FALLBACK_SECONDS = 5.0


class BlinkerPauseLateral:
  def __init__(self) -> None:
    self._last_cfg_t = 0.0
    self.enabled = True
    self.min_speed_ms = 60.0 * CV.MPH_TO_MS
    self.reengage_delay = 0.0
    self.refresh_config(force=True)

    self.blinker_off_timer = 0.0
    self._blinker_was_on = False
    self._off_since: float | None = None
    self._last_time: float | None = None
    self.release_reason = ""
    self.model_settle = ModelSettle()

  def refresh_config(self, force: bool = False) -> None:
    now = time.monotonic()
    if not force and (now - self._last_cfg_t) < 2.0:
      return
    self._last_cfg_t = now
    cfg = load_config()
    self.enabled = bool(cfg.get("blinker_pause_lateral", True))
    self.min_speed_ms = float(cfg.get("blinker_min_speed_mph", 60.0)) * CV.MPH_TO_MS
    self.reengage_delay = max(0.0, float(cfg.get("blinker_reengage_delay_s", 0.0)))

  def reset(self) -> None:
    self._blinker_was_on = False
    self._off_since = None
    self._last_time = None
    self.blinker_off_timer = 0.0
    self.release_reason = ""
    self.model_settle.reset()

  def update(self, CS: car.CarState, lane_changing: bool = False, **model_state) -> bool:
    """Returns True while lateral should stay paused. A lane change that slows below the threshold is finished first."""
    if not self.enabled:
      self.reset()
      return False

    one_blinker = bool(CS.leftBlinker) != bool(CS.rightBlinker)
    paused_condition = one_blinker and CS.vEgo < self.min_speed_ms
    if paused_condition and (self._blinker_was_on or not lane_changing):
      self._blinker_was_on = True
      self.release_reason = ""
    if not self._blinker_was_on:
      return False

    if CS.leftBlinker or CS.rightBlinker:
      self._off_since = None
      self._last_time = None
      self.blinker_off_timer = 0.0
      self.model_settle.reset()
      return True

    now = model_state.get("now")
    if not isinstance(now, (int, float)) or not math.isfinite(now):
      self._off_since = None
      self._last_time = None
      self.model_settle.reset()
      return True

    if self._off_since is None or (self._last_time is not None and now < self._last_time):
      self._off_since = now
      self.model_settle.reset()
    self._last_time = now
    self.blinker_off_timer = now - self._off_since

    state = dict(model_state, speed=CS.vEgo, delay=self.reengage_delay)
    if not self.model_settle.available(**state):
      self.model_settle.reset()
      return True

    early = self.model_settle.update(**state) and self.blinker_off_timer >= max(MIN_SETTLE_SECONDS, self.reengage_delay) - 1e-9
    fallback = self.blinker_off_timer >= max(FALLBACK_SECONDS, self.reengage_delay) - 1e-9
    if early or fallback:
      self._blinker_was_on = False
      self.release_reason = "model" if early else "timeout"
      self.model_settle.reset()
    return self._blinker_was_on
