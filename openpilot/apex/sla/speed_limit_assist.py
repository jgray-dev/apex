"""Apex Speed Limit Assist — exact port of Funnypilot 3.7.14 SLA + SlaCruiseBridge.

Exact behavior preserved:
  - Arming: 0.5 s guard after longitudinal engage, then enters preActive (2.0 s window; Funnypilot: 6.0 s)
    showing directional arrow (up if set speed < limit, down if > limit).
  - Confirm: tapping cruise button in arrow's direction adopts current set speed unchanged
    (button tap swallowed by SlaCruiseBridge) and locks dynamic % offset ratio (clamped ±50%).
    Matching limit during window activates immediately at 0%.
  - Zone change while SLA is off (Apex 1.1.2): asks in the direction the LIMIT changed, whatever the set speed,
    and confirming carries the set speed's offset from the previous zone into the new one.
  - Taking over the set speed (confirm, or a zone change while on) walks it from where it is to the new
    target over ~120 m (0.3..0.8 m/s^2) instead of jumping.
  - Window expiry: outside the 2 s window, cruise taps are plain speed adjustments until
    next zone change or cycling longitudinal control.
  - Predictive set-speed ramp:
    * Downward into slower zone: constant-decel envelope sqrt(v1^2 + 2*a*d_eff),
      a in [0.45, 1.2] m/s^2, max 20 s / 400 m, arriving 3.0 s early, monotone latch.
    * Upward into faster zone: travel-time linear ramp (5..8 s, min 40 m).
    * 3-frame confirmation + 20-frame (1 s) dead-reckoned dropout grace.
    * Mid-ramp manual driver adjustments apply as a DELTA to ratio without wiping it.
  - Pre-zone gas gate: throttle-only coast clamp while ramp holds set speed down AND
    v_ego > target + 0.5 m/s, with 30 s watchdog.
"""
from __future__ import annotations

import math
import time

from opendbc.car.structs import car
from openpilot.apex import load_config
from openpilot.apex.sla.shm import MapSpeedSnapshot, drain_sla_buttons, push_sla_buttons, read_map_speed, read_sla_state, write_sla_state
from openpilot.common.constants import CV

DT_MDL = 0.05  # 20 Hz planner/model tick (stdlib-only, no setproctitle import)

ButtonType = car.CarState.ButtonEvent.Type

ACTIVE_STATES = ("active", "adapting")
ENABLED_STATES = ("preActive", "pending", *ACTIVE_STATES)

DISABLED_GUARD_PERIOD = 0.5
PRE_ACTIVE_WINDOW = 2.0  # s: short on purpose, a driver who wants SLA confirms right away
LIMIT_SPEED_OFFSET_TH = -1.0
V_CRUISE_UNSET = 255.0
RATIO_LIMIT = 0.5

CRUISE_BUTTONS_PLUS = (ButtonType.accelCruise, ButtonType.resumeCruise)
CRUISE_BUTTONS_MINUS = (ButtonType.decelCruise, ButtonType.setCruise)
CONFIRM_HOLD = 0.5
BUTTON_INTENT_FRAMES = int(0.5 / DT_MDL)  # 10 frames = 0.5 s at 20 Hz

RATE_NOM = 0.45            # m/s^2 (~1 mph/s)
RATE_MAX = 1.2             # m/s^2
RAMP_T_MAX = 20.0          # s
RAMP_D_MAX = 400.0         # m
RAMP_ARRIVE_EARLY_T = 3.0  # s of travel

RAMP_UP_T = 5.0
TRANSITION_D = 120.0       # m (~400 ft) to walk the set speed to a new target
TRANSITION_RATE_MIN = 0.3  # m/s^2
TRANSITION_RATE_MAX = 0.8  # m/s^2
RAMP_UP_T_MAX = 8.0
RAMP_UP_D_MIN = 40.0

CONFIRM_N = 3
ENGAGE_GRACE_FRAMES = int(1.0 / DT_MDL)  # 20 frames = 1 s
GATE_V_MARGIN = 0.5
GATE_MAX_FRAMES = int(30.0 / DT_MDL)
RAMP_DISPLACED_TH = 0.2
LATCH_RELEASE_D = 30.0

MIN_SET_SPEED_KPH_METRIC = 30.0
MIN_SET_SPEED_KPH_IMPERIAL = 20.0
V_CRUISE_MAX_KPH = 145.0
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)


class SpeedLimitAssist:
  def __init__(self, is_metric: bool = False):
    self.is_metric = bool(is_metric)
    self._last_cfg_t = 0.0
    self.enabled = True
    self._static_offset_pct = 0.0
    self.refresh_config(force=True)

    self.frame = 0
    self.long_engaged_timer = 0
    self.pre_active_timer = 0
    self.long_enabled = False
    self.long_enabled_prev = False
    self.is_enabled = False
    self.is_active = False

    self.output_v_target = V_CRUISE_UNSET
    self.v_ego = 0.0
    self.a_ego = 0.0
    self.v_offset = 0.0
    self.gas_gate_active = False

    self.v_cruise_target = 0.0
    self._latch = 0.0
    self._d_min = float("inf")
    self._confirm_val = 0.0
    self._confirm_n = 0
    self._engage_grace = 0
    self._engage_target = 0.0
    self._engage_d = 0.0
    self._gate_frames = 0
    self._button_frames = 0

    self.v_cruise_cluster = 0.0
    self.v_cruise_cluster_conv = 0
    self.prev_v_cruise_cluster_conv = 0

    self._has_speed_limit = False
    self._had_speed_limit = False
    self._speed_limit = 0.0
    self._speed_limit_final_last = 0.0
    self.speed_limit_final_last_conv = 0
    self.prev_speed_limit_final_last_conv = 0
    self._next_limit_final = 0.0
    self._next_distance = 0.0

    self.state = "disabled"
    self._state_prev = "disabled"
    self._ask_dir = 0             # +1 up / -1 down: the button that confirms
    self._ask_base = 0.0          # zone change: the previous limit the offset is measured from (0 = current limit)
    self._prev_limit_final = 0.0  # last frame's limit, m/s
    self._transition_rate = 0.0   # m/s^2 while the set speed walks to a new target
    self._ratio = 0.0
    self._driver_delta = 0.0
    self._driver_adjust = False
    self._driver_displaced = False
    self._hold_deadline = {"plus": 0.0, "minus": 0.0}
    self._held_buttons: dict[int, float] = {}
    self._btn_ring_seq = 0

  def refresh_config(self, force: bool = False) -> None:
    now = time.monotonic()
    if not force and (now - self._last_cfg_t) < 2.0:
      return
    self._last_cfg_t = now
    cfg = load_config()
    self.enabled = bool(cfg.get("sla_enabled", True))
    self._static_offset_pct = float(cfg.get("sla_offset_pct", 0.0))

  @property
  def _base_limit(self) -> float:
    return self._speed_limit_final_last

  @property
  def effective_speed_limit_target(self) -> float:
    return self._base_limit * (1.0 + self._ratio) if self._base_limit > 0.0 else 0.0

  @property
  def next_zone_target(self) -> float:
    return self._next_limit_final * (1.0 + self._ratio) if self._next_limit_final > 0.0 else 0.0

  @property
  def v_cruise_cluster_changed(self) -> bool:
    return self.v_cruise_cluster_conv != self.prev_v_cruise_cluster_conv

  @property
  def speed_limit_final_last_changed(self) -> bool:
    return self.speed_limit_final_last_conv != self.prev_speed_limit_final_last_conv

  @property
  def set_speed_matches_limit(self) -> bool:
    return self._base_limit > 0.0 and self.v_cruise_cluster_conv == self.speed_limit_final_last_conv

  @property
  def _ramp_displaced(self) -> bool:
    if self.v_cruise_target <= 0.0 or self._base_limit <= 0.0:
      return False
    return abs(self.v_cruise_target - self._clamp_set_speed(self.effective_speed_limit_target)) > RAMP_DISPLACED_TH

  def _min_set_speed(self) -> float:
    kph = MIN_SET_SPEED_KPH_METRIC if self.is_metric else MIN_SET_SPEED_KPH_IMPERIAL
    return kph * CV.KPH_TO_MS

  def _clamp_set_speed(self, v: float) -> float:
    return min(max(v, self._min_set_speed()), V_CRUISE_MAX_KPH * CV.KPH_TO_MS)

  def observe_buttons(self, button_events) -> None:
    now = time.monotonic()
    for b in button_events:
      if isinstance(b, tuple):
        btype, pressed = b[0], bool(b[1])
      else:
        btype = getattr(b.type, "raw", b.type)
        pressed = bool(b.pressed)
      if btype in CRUISE_BUTTONS_PLUS or btype in CRUISE_BUTTONS_MINUS:
        self._button_frames = BUTTON_INTENT_FRAMES
        if pressed:
          self._held_buttons[int(btype)] = now
        else:
          self._held_buttons.pop(int(btype), None)
      if pressed:
        continue
      if btype in CRUISE_BUTTONS_PLUS:
        self._hold_deadline["plus"] = now + CONFIRM_HOLD
      elif btype in CRUISE_BUTTONS_MINUS:
        self._hold_deadline["minus"] = now + CONFIRM_HOLD

  def observe_button_ring(self) -> None:
    """Drain all 100 Hz button events pushed by card/SlaCruiseBridge since last 20 Hz tick."""
    self._btn_ring_seq, evs = drain_sla_buttons(self._btn_ring_seq)
    if evs:
      self.observe_buttons(evs)

  def _button_event_recent(self) -> bool:
    now = time.monotonic()
    # Expire stale holds (>5 s) in case a release frame was dropped
    if self._held_buttons:
      self._held_buttons = {k: t for k, t in self._held_buttons.items() if now - t < 5.0}
    return self._button_frames > 0 or bool(self._held_buttons)

  def _consume_release(self, kind: str) -> bool:
    now = time.monotonic()
    if now <= self._hold_deadline[kind]:
      self._hold_deadline[kind] = 0.0
      return True
    return False

  def _clear_releases(self) -> None:
    self._hold_deadline = {"plus": 0.0, "minus": 0.0}

  def _set_ratio_from_cluster(self) -> None:
    if self._base_limit > 0.0 and self.v_cruise_cluster > 0.0:
      ratio = (self.v_cruise_cluster - self._base_limit) / self._base_limit
      self._ratio = max(-RATIO_LIMIT, min(RATIO_LIMIT, ratio))

  def _apply_driver_set_speed_change(self) -> None:
    self._driver_adjust = True
    self._driver_displaced = False
    if self._base_limit <= 0.0 or self.v_cruise_cluster <= 0.0:
      self._driver_delta = 0.0
      return
    if self._ramp_displaced:
      self._driver_displaced = True
      self._driver_delta = self.v_cruise_cluster - self.v_cruise_target
      ratio = self._ratio + self._driver_delta / self._base_limit
      self._ratio = max(-RATIO_LIMIT, min(RATIO_LIMIT, ratio))
    else:
      self._driver_delta = 0.0
      self._set_ratio_from_cluster()

  def _active_or_adapting(self) -> str:
    self.v_offset = self.effective_speed_limit_target - self.v_ego
    return "adapting" if self.v_offset < LIMIT_SPEED_OFFSET_TH else "active"

  def _enter_pre_active(self, zone_change: bool = False) -> None:
    """Ask. On a zone change the arrow follows the limit; otherwise it points from the set speed to the limit."""
    self.state = "preActive"
    self.pre_active_timer = int(PRE_ACTIVE_WINDOW / DT_MDL)
    self._clear_releases()
    if zone_change and self._prev_limit_final > 0.0 and self.speed_limit_final_last_changed:
      self._ask_base = self._prev_limit_final
      self._ask_dir = 1 if self._base_limit > self._prev_limit_final else -1
    else:
      self._ask_base = 0.0
      diff = self.speed_limit_final_last_conv - self.v_cruise_cluster_conv
      self._ask_dir = (diff > 0) - (diff < 0)

  def _activate(self) -> None:
    self._ratio = 0.0
    if self._ask_base > 0.0 and self.v_cruise_cluster > 0.0:
      ratio = (self.v_cruise_cluster - self._ask_base) / self._ask_base  # offset from the zone the speed was set in
      self._ratio = max(-RATIO_LIMIT, min(RATIO_LIMIT, ratio))
    else:
      self._set_ratio_from_cluster()
    self.state = self._active_or_adapting()
    self._ask_dir = 0
    self._ask_base = 0.0
    self._clear_releases()

  def _confirm_pressed(self) -> bool:
    if self._base_limit <= 0.0:
      return False
    if self._ask_dir > 0:
      return self._consume_release("plus")
    if self._ask_dir < 0:
      return self._consume_release("minus")
    return False

  def _update_state_machine(self) -> tuple[bool, bool]:
    self.long_engaged_timer = max(0, self.long_engaged_timer - 1)
    self.pre_active_timer = max(0, self.pre_active_timer - 1)

    if self.state != "disabled":
      if not self.long_enabled or not self.enabled:
        self.state = "disabled"
        self._ratio = 0.0
        self._ask_dir = 0
        self._ask_base = 0.0
        self._held_buttons.clear()
        self._clear_releases()
      elif self.state in ACTIVE_STATES:
        if self.v_cruise_cluster_changed and self._button_event_recent():
          self._apply_driver_set_speed_change()
        self.state = self._active_or_adapting()
        self._clear_releases()
      elif self.state == "preActive":
        if (self._ask_dir == 0 and self.set_speed_matches_limit) or self._confirm_pressed():
          self._activate()
        elif self.speed_limit_final_last_changed and self._has_speed_limit:
          self._enter_pre_active(zone_change=True)
        elif self.pre_active_timer <= 0 or not self._has_speed_limit:
          self.state = "inactive"
          self._clear_releases()
      else:  # inactive (armed)
        if self._has_speed_limit and (self.speed_limit_final_last_changed or not self._had_speed_limit):
          self._enter_pre_active(zone_change=True)
        else:
          self._clear_releases()
    else:  # disabled
      if self.long_enabled and self.enabled:
        if not self.long_enabled_prev:
          self.long_engaged_timer = int(DISABLED_GUARD_PERIOD / DT_MDL)
        elif self.long_engaged_timer <= 0:
          if self._has_speed_limit:
            self._enter_pre_active()
          else:
            self.state = "inactive"
            self._clear_releases()

    return self.state in ENABLED_STATES, self.state in ACTIVE_STATES

  @staticmethod
  def _transition(v0: float, v1: float) -> float:
    a = abs(v1 ** 2 - v0 ** 2) / (2.0 * TRANSITION_D)
    return min(max(a, TRANSITION_RATE_MIN), TRANSITION_RATE_MAX)

  def _update_cruise_ramp(self) -> None:
    if not self.is_active or self._base_limit <= 0.0:
      self._transition_rate = 0.0
      self.v_cruise_target = 0.0
      self._latch = 0.0
      self._d_min = float("inf")
      self._confirm_n = 0
      self._engage_grace = 0
      self._driver_delta = 0.0
      self._driver_adjust = False
      self._driver_displaced = False
      return

    current_target = self.effective_speed_limit_target
    if self.speed_limit_final_last_changed or self.v_cruise_target <= 0.0:
      # start from the set speed as it is and walk to the new target (no sudden gas or brake)
      if self.v_cruise_target > 0.0:
        start = self.v_cruise_target
      else:
        start = self.v_cruise_cluster if self.v_cruise_cluster > 0.0 else current_target
      self.v_cruise_target = self._clamp_set_speed(start)
      goal = self._clamp_set_speed(current_target)
      self._transition_rate = self._transition(self.v_cruise_target, goal) if abs(goal - self.v_cruise_target) > 0.05 else 0.0
      self._latch = 0.0
      self._d_min = float("inf")
      self._confirm_n = 0
      self._engage_grace = 0
      self._driver_delta = 0.0
      self._driver_adjust = False
      self._driver_displaced = False
      return

    if self._button_event_recent():
      if self._driver_adjust:
        if self._driver_displaced:
          self.v_cruise_target = self._clamp_set_speed(self.v_cruise_target + self._driver_delta)
          if self._latch > 0.0:
            self._latch = self._clamp_set_speed(self._latch + self._driver_delta)
        else:
          self.v_cruise_target = self._clamp_set_speed(current_target)
          self._latch = 0.0
          self._d_min = float("inf")
        self._driver_adjust = False
        self._driver_displaced = False
        self._driver_delta = 0.0
        self._transition_rate = 0.0  # the driver picked a speed: theirs is used as is
      return

    next_final = self._next_limit_final
    if next_final > 0.0 and abs(next_final - self._confirm_val) < 0.1:
      self._confirm_n += 1
    else:
      self._confirm_val = next_final
      self._confirm_n = 1

    next_target = self.next_zone_target
    d = self._next_distance
    if self._confirm_n >= CONFIRM_N and next_target > 0.0 and d > 0.0:
      self._engage_grace = ENGAGE_GRACE_FRAMES
      self._engage_target = next_target
      self._engage_d = d
    elif self._engage_grace > 0:
      self._engage_grace -= 1
      self._engage_d = max(0.1, self._engage_d - self.v_ego * DT_MDL)
      next_target = self._engage_target
      d = self._engage_d
    else:
      next_target = 0.0
      d = 0.0

    engaged = next_target > 0.0 and d > 0.0
    target = current_target
    if engaged and next_target < current_target:
      dv = current_target - next_target
      a = max(dv / RAMP_T_MAX, (current_target ** 2 - next_target ** 2) / (2.0 * RAMP_D_MAX))
      a = min(max(a, RATE_NOM), RATE_MAX)
      d_eff = max(0.0, d - self.v_ego * RAMP_ARRIVE_EARLY_T)
      target = min(current_target, (next_target ** 2 + 2.0 * a * d_eff) ** 0.5)

      self._d_min = min(self._d_min, d)
      if d > self._d_min + LATCH_RELEASE_D:
        self._latch = 0.0
        self._d_min = d
      if self._latch > 0.0:
        target = min(target, self._latch)
      self._latch = target
    elif engaged and next_target > current_target:
      self._latch = 0.0
      self._d_min = float("inf")
      dv = next_target - current_target
      t_up = min(RAMP_UP_T_MAX, max(RAMP_UP_T, dv / RATE_NOM))
      d_up = max(RAMP_UP_D_MIN, self.v_ego * t_up)
      blend = max(0.0, min(1.0, 1.0 - d / d_up))
      target = current_target + dv * blend
    else:
      self._latch = 0.0
      self._d_min = float("inf")

    rate = self._transition_rate if self._transition_rate > 0.0 and not engaged else RATE_MAX
    max_step = rate * DT_MDL
    target = min(max(target, self.v_cruise_target - max_step), self.v_cruise_target + max_step)
    self.v_cruise_target = self._clamp_set_speed(target)
    if abs(self.v_cruise_target - self._clamp_set_speed(current_target)) < 0.05 or engaged:
      self._transition_rate = 0.0

  def _update_gas_gate(self) -> None:
    if not self.is_active or self.v_cruise_target <= 0.0:
      self.gas_gate_active = False
      self._gate_frames = 0
      return
    ceiling = self._clamp_set_speed(self.effective_speed_limit_target)
    holding_down = self.v_cruise_target < ceiling - 0.1
    above_target = self.v_ego > self.v_cruise_target + GATE_V_MARGIN
    if not (holding_down and above_target):
      self.gas_gate_active = False
      self._gate_frames = 0
      return
    self._gate_frames += 1
    self.gas_gate_active = self._gate_frames <= GATE_MAX_FRAMES

  def update(self, *, long_enabled: bool, v_ego: float, a_ego: float, v_cruise_kph: float,
             is_metric: bool, button_events=(), map_snap: MapSpeedSnapshot | None = None,
             publish: bool = True) -> float:
    """Update SLA at 20 Hz. Returns v_target (m/s) or V_CRUISE_UNSET."""
    self.refresh_config()
    self.is_metric = bool(is_metric)
    if button_events:
      self.observe_buttons(button_events)

    if map_snap is None:
      map_snap = read_map_speed()

    self.long_enabled = bool(long_enabled)
    self.v_ego = max(0.0, float(v_ego)) if math.isfinite(v_ego) else 0.0
    self.a_ego = float(a_ego) if math.isfinite(a_ego) else 0.0

    # Resolve map speed limit + monotonic age distance advance (clock-domain safe)
    if map_snap.valid and map_snap.speed_limit > 0.0:
      map_age = max(0.0, time.monotonic() - map_snap.ts) if map_snap.ts > 0.0 else 0.0
      self._speed_limit = map_snap.speed_limit
      self._speed_limit_final_last = map_snap.speed_limit * (1.0 + self._static_offset_pct * 0.01)
      self._has_speed_limit = True
      if map_snap.next_speed_limit > 0.0:
        self._next_limit_final = map_snap.next_speed_limit * (1.0 + self._static_offset_pct * 0.01)
        self._next_distance = max(0.0, map_snap.next_distance - self.v_ego * map_age)
      else:
        self._next_limit_final = 0.0
        self._next_distance = 0.0
    else:
      self._has_speed_limit = False
      self._next_limit_final = 0.0
      self._next_distance = 0.0

    speed_conv = CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH
    v_cruise_ms = float(v_cruise_kph) * CV.KPH_TO_MS if (0.0 < v_cruise_kph < V_CRUISE_UNSET) else 0.0
    self.v_cruise_cluster = v_cruise_ms
    self.v_cruise_cluster_conv = round(v_cruise_ms * speed_conv)
    self.speed_limit_final_last_conv = round(self._speed_limit_final_last * speed_conv)
    self.v_offset = self.effective_speed_limit_target - self.v_ego

    self._state_prev = self.state
    self.is_enabled, self.is_active = self._update_state_machine()
    self._update_cruise_ramp()
    self._update_gas_gate()
    self._button_frames = max(0, self._button_frames - 1)

    self.long_enabled_prev = self.long_enabled
    self._had_speed_limit = self._has_speed_limit
    self.prev_v_cruise_cluster_conv = self.v_cruise_cluster_conv
    self.prev_speed_limit_final_last_conv = self.speed_limit_final_last_conv
    if self._has_speed_limit:
      self._prev_limit_final = self._speed_limit_final_last
    self.frame += 1

    if self.is_active and self._base_limit > 0.0:
      self.output_v_target = self.v_cruise_target if self.v_cruise_target > 0.0 else self.effective_speed_limit_target
    else:
      self.output_v_target = V_CRUISE_UNSET

    req_plus = self.state == "preActive" and self._base_limit > 0.0 and self._ask_dir > 0
    req_minus = self.state == "preActive" and self._base_limit > 0.0 and self._ask_dir < 0
    if publish:
      write_sla_state(
        state=self.state,
        v_cruise_target=self.v_cruise_target if self.is_active else 0.0,
        gas_gate=self.gas_gate_active,
        speed_limit=self._speed_limit if self._has_speed_limit else 0.0,
        next_limit=map_snap.next_speed_limit if (map_snap.valid and map_snap.next_speed_limit > 0.0) else 0.0,
        next_distance=self._next_distance,
        ratio=self._ratio,
        req_plus=req_plus,
        req_minus=req_minus,
        pre_active_left=self.pre_active_timer * DT_MDL if self.state == "preActive" else 0.0,
      )
    return self.output_v_target


class SlaCruiseBridge:
  """Runs in card (100 Hz) to swallow preActive confirm taps and follow SLA's ramp on the display grid."""

  def __init__(self):
    self._prev_state = "disabled"
    self._ramp_hold_frames = 0
    self._held_buttons: dict[int, float] = {}
    self._snap = read_sla_state()

  def pre_active_confirm(self, button_type, long_press: bool = False) -> bool:
    if long_press:
      return False
    snap = read_sla_state()
    self._snap = snap
    if snap.valid and (snap.state == "preActive" or self._prev_state == "preActive"):
      if button_type == ButtonType.accelCruise and snap.req_plus:
        return True
      if button_type == ButtonType.decelCruise and snap.req_minus:
        return True
    return False

  def update_v_cruise(self, CS, enabled: bool, is_metric: bool, v_cruise_kph: float) -> float:
    snap = read_sla_state()
    self._snap = snap
    sla_active = snap.valid and snap.state in ACTIVE_STATES and self._prev_state in ACTIVE_STATES
    now = time.monotonic()

    if not enabled or not getattr(getattr(CS, "cruiseState", None), "available", True):
      self._held_buttons.clear()

    if CS.buttonEvents:
      push_sla_buttons(CS.buttonEvents)
      for b in CS.buttonEvents:
        btype = getattr(b.type, "raw", b.type)
        try:
          bi = int(btype)
        except (TypeError, ValueError):
          continue
        if b.pressed:
          self._held_buttons[bi] = now
        else:
          self._held_buttons.pop(bi, None)
      self._ramp_hold_frames = 60  # ~0.6 s grace after last button edge

    # Expire stuck holds (>5 s) in case a release event was dropped
    if self._held_buttons:
      self._held_buttons = {k: t for k, t in self._held_buttons.items() if now - t < 5.0}

    # Keep hold active for entire duration of a long press so SLA never snaps speed back
    if self._held_buttons:
      self._ramp_hold_frames = 60
    elif self._ramp_hold_frames > 0:
      self._ramp_hold_frames -= 1
    elif enabled and sla_active and snap.v_cruise_target > 0.0:
      disp = round(snap.v_cruise_target * (CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH))
      target_kph = disp * (1.0 if is_metric else IMPERIAL_INCREMENT)
      v_min = MIN_SET_SPEED_KPH_METRIC if is_metric else MIN_SET_SPEED_KPH_IMPERIAL
      v_cruise_kph = float(min(max(target_kph, v_min), V_CRUISE_MAX_KPH))

    self._prev_state = snap.state if snap.valid else "disabled"
    return v_cruise_kph
