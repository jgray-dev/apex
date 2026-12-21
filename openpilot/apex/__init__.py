"""Apex: custom driving stack layered cleanly on Openpilot 1.0 (release-tizi).

All Apex feature switches and core control primitives live here so upstream Openpilot
files stay minimal (1-3 line `# apex` hooks) with zero on-device C++ rebuilds.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Any

APEX_VERSION = "1.1.11"

# Core feature switches
IGNORE_SEATBELT = True          # seatbelt unlatched never disengages or blocks
IGNORE_ESC = True               # ESC/TCS off never disengages or blocks (espActive kept)
DRIVER_MONITORING_OFF = True    # DM model runs only in Driver View; dmonitoringd publishes 20 Hz stub
MADS_ENABLED = True             # independent lateral & longitudinal control (MADS)
BRAKE_ASSIST_ENABLED = True     # closed-loop lag-aware brake verification (K5-fitted)
LATERAL_FILTERS_ENABLED = True  # Funnypilot 3.7.14 lateral filter pipeline
ENFORCE_FOLLOW = True           # Funnypilot 3.7.14 follow distances & jerk factors
FRESH_SET_PLUS_2MPH = True      # +2 mph on fresh SET; retained RES intent
SLA_ENABLED = True              # Funnypilot Speed Limit Assist (tap-to-adopt + predictive ramp)
JETLINK_ENABLED = True          # Jetlink phone big models + silent mid-drive ShadowUpgrade
ALERT_VOLUME = 0.4              # every comma sound, takeover alarms included, at 40% of stock volume
QUIET_ALERTS = True             # UI peace updates (quiet routine alerts, soft speedTooHigh, hide UploadsIgnored)

# Panda safety alternative_experience bit for hardware MADS lateral permission
ALT_EXP_MADS = 1 << 5  # 32

# Persistent Apex JSON config (avoids modifying compiled common/params_keys.h)
CONFIG_DIR = Path(os.environ.get("APEX_DATA_DIR", "/data/apex"))
CONFIG_PATH = CONFIG_DIR / "config.json"

DEFAULT_CONFIG: dict[str, Any] = {
  "mads_enabled": True,
  "blinker_pause_lateral": True,
  "lane_change_min_mph": 45.0,   # the blinker changes lanes from here up (if there is a lane), below it steering pauses for a turn
  "blinker_reengage_delay_s": 0.0,
  "sla_enabled": True,
  "sla_offset_pct": 0.0,
  "stop_distance_m": 4.5,
  "jetlink_mode": "usb",        # "off" | "usb" | "ios"
  "jetlink_charge_phone": False,
  "jetlink_auto_upgrade": True,
  "osm_state": "US",
  "auto_update_offroad": True,
  "edge_glow": True,
  "follow_bar": True,
  "brake_dot": True,
  "downhill_coast": True,       # roll up to downhill_coast_pct over the set speed downhill (no lead) instead of braking
  "downhill_coast_pct": 10.0,
}


def load_config() -> dict[str, Any]:
  cfg = dict(DEFAULT_CONFIG)
  try:
    raw = CONFIG_PATH.read_text(encoding="utf-8")
    data = json.loads(raw)
    if isinstance(data, dict):
      cfg.update(data)
  except (OSError, ValueError, TypeError):
    pass
  return cfg


def save_config(updates: dict[str, Any]) -> dict[str, Any]:
  cfg = load_config()
  cfg.update(updates)
  try:
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    tmp = CONFIG_PATH.with_suffix(".tmp")
    tmp.write_text(json.dumps(cfg, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    os.replace(tmp, CONFIG_PATH)
  except OSError:
    pass
  return cfg


# ---------------------------------------------------------------------------
# B1: Low-speed lateral torque taper (10 mph -> 0 mph)
# ---------------------------------------------------------------------------
TAPER_FULL_MPH = 10.0
_MS_TO_MPH = 2.2369362920544


def torque_taper_scale(v_ego: float) -> float:
  """Linear 0..1 multiplier on lateral torque for v_ego (m/s); NaN/negative -> 0."""
  if not isinstance(v_ego, (int, float)) or not math.isfinite(v_ego):
    return 0.0
  mph = v_ego * _MS_TO_MPH
  if mph <= 0.0:
    return 0.0
  return min(1.0, mph / TAPER_FULL_MPH)


# ---------------------------------------------------------------------------
# B2: soft lateral engage ramp: 0.3 s on engage, 1.5 s coming back from a blinker pause
# ---------------------------------------------------------------------------
SOFT_ENGAGE_RAMP_S = 0.30
BLINKER_RESUME_RAMP_S = 1.5


class TorqueRamp:
  """Ramps lateral torque 0 -> 1 whenever lateral engages, more slowly after a blinker pause."""

  def __init__(self, dt: float, ramp_s: float = SOFT_ENGAGE_RAMP_S, resume_s: float = BLINKER_RESUME_RAMP_S):
    self.step = dt / max(ramp_s, 1e-3)
    self.resume_step = dt / max(resume_s, 1e-3)
    self.scale = 0.0
    self.resuming = False

  def after_pause(self) -> None:
    """The next ramp up is the slow one."""
    self.resuming = True

  def update(self, lat_active: bool) -> float:
    if lat_active:
      self.scale = min(1.0, self.scale + (self.resume_step if self.resuming else self.step))
      if self.scale >= 1.0 - 1e-9:
        self.scale, self.resuming = 1.0, False
    else:
      self.scale = 0.0
    return self.scale


# ---------------------------------------------------------------------------
# Core 5: Closed-loop brake verification / BrakeAssist (Perihelion v3, K5-fitted)
# ---------------------------------------------------------------------------
# On the 2021 Kia K5 the ESC answers SCC braking requests late and builds slowly. Shortfall is judged
# against what the brakes SHOULD be delivering by now (delayed + rate-limited + filtered reference model).
# The 12/19 drive (route 00000023, 1.1.4) fits ~0.4 s / ~0.5 m/s^3 / ~0.5 s and ~80% of a steady request,
# but a replay of it with that slower reference shed speed later (car up to 2.6 m/s over the plan vs
# 1.65 m/s): the reference below being a bit early is what makes the boost come in early enough.
# What felt unsure in that drive (fixed in 1.1.6): the boost grew back while the plan eased and the lead
# pulled away, and kept pushing once the car already braked harder than asked. Now it only lets go then.
BRAKE_ASSIST_START = -0.3     # m/s^2: only assist real braking requests
BRAKE_ASSIST_KI = 3.0         # 1/s: integral make-up rate
BRAKE_ASSIST_KP = 0.0         # no instant term: only lasting shortfall is made up
BRAKE_ASSIST_MAX = 0.6        # m/s^2 max extra braking command (1.0 until 1.1.0: it piled on late in a stop)
BRAKE_ASSIST_RATE = 3.0       # m/s^3 max boost growth rate
BRAKE_ASSIST_RELEASE = 1.5    # m/s^3 boost release rate when target eases (4.0 until 1.1.0: braking dropped all at once)
BRAKE_ASSIST_DEADBAND = 0.1   # m/s^2 shortfall deadband
BRAKE_LAG_S = 0.30            # s hydraulic/ECU dead-time
BRAKE_TAU_S = 0.30            # s settling time constant
BRAKE_BUILD_RATE = 0.8        # m/s^3 K5 hydraulic build rate
BRAKE_EASE_RATE = 0.25        # m/s^3: a request rising faster than this is easing off, the boost only lets go
BRAKE_EASE_TAU_S = 0.20       # s filter on the request's rate (the plan only changes at 20 Hz)


# With the car off, the comma stays up (Wi-Fi, Web UI, SSH, uploads) for at most this long, then powers
# itself down; the next ignition boots it again. Stock allows 30 h, but also powers down once its estimate of
# the car battery's charge (45 W while driving, at most 30 Wh) runs out, which after a short drive was an hour
# or two. Apex drops that estimate and keeps the real guard: the car battery under 11.8 V still powers it down.
OFFROAD_MAX_S = 16 * 3600
OFFROAD_BATTERY_ESTIMATE = False


# The planner picks its target this far ahead in the plan to cover the actuator lag. Stock assumes 0.5 s for
# every Hyundai/Kia; the K5's brakes only start ~0.3 s after a request (fitted on the 11/26-11/28 drives), so
# braking began late, the gap closed, and each correction had to be harder than the last.
# Only the planner's own (MPC) target uses this: the driving model keeps the 0.5 s it was built for.
K5_LONG_LOOKAHEAD_S = 0.8
K5_FINGERPRINTS = ("KIA_K5_2021",)

# Braking may ease off at most this fast while moving, so a lead that pulls away or changes lanes
# doesn't drop the brakes all at once. Below the speed, stops and launches are left alone.
BRAKE_RELEASE_JERK = 1.5      # m/s^3
BRAKE_RELEASE_MIN_SPEED = 3.0  # m/s (~7 mph)


def long_lookahead(CP) -> float:
  """Seconds ahead in the plan the longitudinal planner takes its target from."""
  stock = float(getattr(CP, "longitudinalActuatorDelay", 0.5))
  if str(getattr(CP, "carFingerprint", "")) in K5_FINGERPRINTS:
    return max(stock, K5_LONG_LOOKAHEAD_S)
  return stock


# The dash speedometer reads high (the K5's CLU15 speed is over the wheel speed, and the dash adds ~0.6 mph
# converting it), while the planner held the true wheel speed at MAX: the dash and the comma both showed ~1 mph over.
CLUSTER_RATIO_MAX = 1.05       # never slow down more than 5% for it
CLUSTER_LEARN_MIN_SPEED = 8.0  # m/s (~18 mph): below, one mph of rounding is too large a share
CLUSTER_LEARN_TAU = 60.0       # s


def displayed_set_speed(v_cruise_kph: float, is_metric: bool) -> float:
  """The set speed as the MAX box shows it (whole mph), in m/s. Steps of 1.6 kph made 60 mph mean 59.65."""
  if is_metric:
    return v_cruise_kph / 3.6
  return round(v_cruise_kph * 0.621371) * 0.44704


class ClusterSpeed:
  """Learns how far the dash speedometer reads over the true speed, so cruise holds what the dash shows."""

  def __init__(self, dt: float, tau: float = CLUSTER_LEARN_TAU):
    self.dt, self.tau = dt, tau
    self.raw = 1.0
    self.n = 0

  @property
  def ratio(self) -> float:
    return min(CLUSTER_RATIO_MAX, max(1.0, self.raw))

  def update(self, v_ego: float, v_cluster: float) -> float:
    if (isinstance(v_ego, (int, float)) and isinstance(v_cluster, (int, float)) and math.isfinite(v_ego) and
        math.isfinite(v_cluster) and v_ego >= CLUSTER_LEARN_MIN_SPEED and v_cluster > 0.0):
      r = v_cluster / v_ego
      if 0.95 <= r <= 1.10:  # anything further out is a bad sample, not the speedometer
        self.n += 1
        self.raw += (r - self.raw) * max(1.0 / self.n, self.dt / self.tau)
    return self.ratio


class BrakeRelease:
  """Limits how fast the braking command eases off. It never adds braking: it only holds what was asked a moment ago."""

  def __init__(self, dt: float, jerk: float = BRAKE_RELEASE_JERK):
    self.step = jerk * dt
    self.last: float | None = None

  def reset(self) -> None:
    self.last = None

  def update(self, accel: float, active: bool, v_ego: float, pedal: bool) -> float:
    if not active or pedal or not math.isfinite(accel) or not math.isfinite(v_ego):
      self.last = None
      return accel
    if self.last is not None and self.last < 0.0 and accel > self.last and v_ego >= BRAKE_RELEASE_MIN_SPEED:
      accel = min(accel, self.last + self.step)
    self.last = accel
    return accel


class BrakeAssist:
  """Closed-loop lag-aware brake verification. Only ever adds braking; never reduces it."""

  def __init__(self, dt: float, accel_min: float = -3.5):
    self.dt = dt
    self.accel_min = accel_min
    self.boost = 0.0
    self._delay = [0.0] * max(1, round(BRAKE_LAG_S / dt))
    self._i = 0
    self.expected = 0.0
    self._ramp = 0.0
    self._last_target: float | None = None
    self.target_rate = 0.0  # m/s^3, filtered: > BRAKE_EASE_RATE means the request is easing off

  def _reset(self, a_ego: float) -> None:
    self.boost = 0.0
    a = min(0.0, a_ego) if math.isfinite(a_ego) else 0.0
    self._delay = [a] * len(self._delay)
    self.expected = a
    self._ramp = a
    self._last_target = None
    self.target_rate = 0.0

  def _let_go(self, target: float) -> float:
    self.boost = min(0.0, self.boost + BRAKE_ASSIST_RELEASE * self.dt)
    return max(self.accel_min, min(target, target + self.boost))

  def update(self, target: float, a_ego: float, v_ego: float, active: bool, pedal: bool, stopping: bool) -> float:
    if not (math.isfinite(target) and math.isfinite(a_ego) and math.isfinite(v_ego)):
      self._reset(0.0)
      return target
    if not active or pedal:
      self._reset(a_ego)
      return target
    delayed = self._delay[self._i]
    self._delay[self._i] = min(0.0, target)
    self._i = (self._i + 1) % len(self._delay)
    du = delayed - self._ramp
    self._ramp += max(-BRAKE_BUILD_RATE * self.dt, du)
    self.expected += (self._ramp - self.expected) * min(1.0, self.dt / BRAKE_TAU_S)
    if self._last_target is not None:
      rate = (target - self._last_target) / self.dt
      self.target_rate += (rate - self.target_rate) * min(1.0, self.dt / BRAKE_EASE_TAU_S)
    self._last_target = target
    if target > BRAKE_ASSIST_START or stopping:
      return self._let_go(target)
    # the request is easing (lead pulling away, gap opening) or the car already brakes harder than asked:
    # extra braking now only overshoots, so it lets go and never grows back
    if self.target_rate > BRAKE_EASE_RATE or a_ego < target - BRAKE_ASSIST_DEADBAND:
      return self._let_go(target)
    if a_ego <= target:  # braking as hard as asked: hold what it has, add nothing
      return self._apply(target, v_ego)
    shortfall = self.expected - a_ego if self.expected <= BRAKE_ASSIST_START else 0.0
    if shortfall < -BRAKE_ASSIST_DEADBAND:
      self.boost += max(-BRAKE_ASSIST_RATE * self.dt, BRAKE_ASSIST_KI * shortfall * self.dt)
    elif shortfall > BRAKE_ASSIST_DEADBAND:
      self.boost = min(0.0, self.boost + BRAKE_ASSIST_KI * shortfall * self.dt)
    self.boost = max(-BRAKE_ASSIST_MAX, min(0.0, self.boost))
    return self._apply(target, v_ego, BRAKE_ASSIST_KP * min(0.0, shortfall))

  def _apply(self, target: float, v_ego: float, instant: float = 0.0) -> float:
    extra = self.boost + instant
    extra *= min(1.0, max(0.0, v_ego / 3.0))  # smooth final stop below ~7 mph
    return max(self.accel_min, min(target, target + extra))


# ---------------------------------------------------------------------------
# C1: Funnypilot 3.7.14 follow distances & jerk factors, 32% closer on the highway
#     (with realistic 4.5 m stopped gap now that BrakeAssist fixes braking)
# ---------------------------------------------------------------------------
FOLLOW_S = {0: 1.25, 1: 1.60, 2: 2.05}    # aggressive, standard, relaxed
FOLLOW_LOW_SPEED_CUSHION_S = 0.35         # full below 4 m/s (~9 mph), gone by 14 m/s (~31 mph)
FOLLOW_CUSHION_BP = (4.0, 14.0)
FOLLOW_HIGHWAY_SCALE = 0.68               # 0.85 / 1.09 / 1.39 s: from 14 m/s (~31 mph) on, all of it at 27 m/s (~60 mph)
FOLLOW_HIGHWAY_BP = (14.0, 27.0)
STOP_DISTANCE_TARGET = 4.5                # ~14.8 ft (~1 car length bumper-to-bumper; stock OP 1.0 = 6.0 m)
STOP_DISTANCE_STOCK = 6.0
STOP_DISTANCE_MIN = 3.5
STOP_DISTANCE_MAX = 8.0
FOLLOW_STOPPED_EXTRA_M = STOP_DISTANCE_TARGET - STOP_DISTANCE_STOCK  # -1.5 m
JERK_FACTORS = {0: 0.5, 1: 1.0, 2: 2.0}   # aggressive, standard, relaxed

_stop_dist_cache: tuple[float, float] = (0.0, STOP_DISTANCE_TARGET)


def stop_distance_m() -> float:
  """Target stopped bumper-to-bumper gap (m), overridable via /data/apex/config.json."""
  global _stop_dist_cache
  import time
  now = time.monotonic()
  if now - _stop_dist_cache[0] < 5.0 and _stop_dist_cache[0] > 0.0:
    return _stop_dist_cache[1]
  val = STOP_DISTANCE_TARGET
  try:
    raw = load_config().get("stop_distance_m", STOP_DISTANCE_TARGET)
    if isinstance(raw, (int, float)) and math.isfinite(raw):
      val = max(STOP_DISTANCE_MIN, min(STOP_DISTANCE_MAX, float(raw)))
  except Exception:
    val = STOP_DISTANCE_TARGET
  _stop_dist_cache = (now, val)
  return val


def stop_distance_extra_m() -> float:
  """Delta relative to Openpilot 1.0's compiled STOP_DISTANCE (6.0 m). Negative = stop closer."""
  return stop_distance_m() - STOP_DISTANCE_STOCK

_PERSONALITY_NAMES = {"aggressive": 0, "standard": 1, "relaxed": 2}


def personality_index(personality: Any) -> int:
  """Return 0/1/2 from plain int or capnp _DynamicEnum safely (never raises)."""
  raw = getattr(personality, "raw", personality)
  try:
    i = int(raw)
  except (TypeError, ValueError):
    i = _PERSONALITY_NAMES.get(str(personality), 1)
  return i if i in FOLLOW_S else 1


def follow_time(personality: Any, v_ego: float | None = None) -> float:
  """Funnypilot 3.7.14 speed-adjusted follow headway, shortened at highway speeds."""
  t = FOLLOW_S[personality_index(personality)]
  if v_ego is not None and math.isfinite(v_ego):
    lo, hi = FOLLOW_CUSHION_BP
    frac = min(1.0, max(0.0, (hi - v_ego) / (hi - lo)))
    t += FOLLOW_LOW_SPEED_CUSHION_S * frac
    lo, hi = FOLLOW_HIGHWAY_BP
    t *= 1.0 - (1.0 - FOLLOW_HIGHWAY_SCALE) * min(1.0, max(0.0, (v_ego - lo) / (hi - lo)))
  return float(t)


def jerk_factor(personality: Any) -> float:
  """Exact Funnypilot 3.7.14 MPC jerk factor per personality."""
  return float(JERK_FACTORS[personality_index(personality)])


def desired_follow_distance(v_ego: float, personality: Any) -> float:
  """Held steady-state following gap (m) for the 3D road-projected follow guide bar."""
  v = max(0.0, float(v_ego)) if math.isfinite(v_ego) else 0.0
  return follow_time(personality, v) * v + stop_distance_m()
