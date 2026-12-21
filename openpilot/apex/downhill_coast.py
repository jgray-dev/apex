"""Downhill coast (Apex 1.1.10): roll up to 10% over the set speed downhill instead of riding the brakes.

Stock cruise holds the set speed exactly: going downhill it brakes the whole way down (up to -0.5 m/s^2), and at
the bottom the speed it shed has to be bought back with gas. Here, once the hill is steep enough that the car
would speed up on its own, cruise asks for what the car does with neither pedal (gravity minus the K5's rolling
and air resistance) and lets the speed rise to `downhill_coast_pct` (10%) over the set speed. Cruise only brakes at
that cap. After the hill it keeps coasting until the speed falls back to the set speed, so the extra speed is spent
instead of braked away.

Only the cruise target changes. The lead (MPC), the model (e2e, curves, stops) and BrakeAssist still brake exactly
as before, so coasting can never brake less for a car, a curve or a stop. It is off, and stock cruise brakes back to
the set speed, whenever:
  - a lead is within 3 s, or the planner would close on one within 20 s even at the cap;
  - the driver lowers the set speed (until the speed is back down to it), or presses the gas;
  - SLA is pulling the set speed down, or its pre-zone gas gate is on;
  - the grade isn't known yet (no GPS fix since the pitch offset was last learned), below 18 mph, or long is off.

Grade: carControl.orientationNED pitch reads 1.1-1.7 deg nose-up compared with the GPS grade on the user's K5
(routes 21-2e, varies by drive), so the offset is learned against GPS vertical speed (60 s average, 1 Hz) and kept
in /data/apex/coast_pitch_bias.json for the next drive.
"""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

from openpilot import apex

G = 9.81
# K5 coast-down, fitted from 887 s of the driver coasting (no pedal, not engaged) against GPS grade: resid std 0.13
RESIST_C0 = 0.29        # m/s^2
RESIST_C2 = 0.000135    # m/s^2 per (m/s)^2
ENTER_A = 0.05          # starts once gravity beats resistance by this much (the car would speed up by itself)
EXIT_MARGIN = 0.1       # m/s: hands back this close to the set speed (stock asks the same -0.1 there)
MIN_SPEED = 8.0         # m/s (18 mph): GPS grade is poor below this, and it's town driving
COAST_A_MIN = -1.0      # never ask for more than this much natural slowdown (steep climb straight after)
CRUISE_A_MIN = -0.5     # stock cruise's hardest braking (longitudinal_planner.A_CRUISE_MIN)

LEAD_GAP_S = 3.0        # a lead this close (time gap) stops coasting
LEAD_GAP_M = 10.0
LEAD_CLOSE_S = 20.0     # ... and so does one we'd reach within this long at the cap
LEAD_HOLD_S = 3.0       # a lead that just went away keeps it off this long

PITCH_TAU_S = 1.0
BIAS_TAU_S = 60.0       # GPS samples (1 Hz)
BIAS_MIN_SAMPLES = 20
BIAS_MAX_DEG = 5.0      # a learned offset outside this is a bad mount/calibration: no coasting
BIAS_SAVE_S = 300.0
BIAS_PATH = apex.CONFIG_DIR / "coast_pitch_bias.json"
CONFIG_REFRESH_S = 5.0


def resistance(v: float) -> float:
  """What the K5 slows by with neither pedal on the flat, m/s^2 (positive)."""
  return RESIST_C0 + RESIST_C2 * v * v


def natural_accel(v: float, grade_rad: float) -> float:
  """The K5's acceleration with neither pedal on this grade (positive grade = uphill)."""
  return -G * math.sin(grade_rad) - resistance(v)


class PitchBias:
  """Learns how far the carControl pitch reads above the true grade, from GPS vertical speed."""

  def __init__(self, path: Path | None = None, clock=time.monotonic):
    self.path = path if path is not None else BIAS_PATH
    self.clock = clock
    self.bias = 0.0           # rad
    self.samples = 0
    self._last_gps_t = -1.0
    self._saved_bias = None
    self._saved_at = clock()
    self._load()

  @property
  def ready(self) -> bool:
    return self.samples >= BIAS_MIN_SAMPLES and abs(math.degrees(self.bias)) <= BIAS_MAX_DEG

  def _load(self) -> None:
    try:
      data = json.loads(self.path.read_text(encoding="utf-8"))
      b = float(data["bias_rad"])
      if math.isfinite(b) and abs(math.degrees(b)) <= BIAS_MAX_DEG:
        self.bias = b
        self.samples = BIAS_MIN_SAMPLES  # trusted, and it keeps learning
        self._saved_bias = b
    except (OSError, ValueError, TypeError, KeyError):
      pass

  def _save(self) -> None:
    try:
      self.path.parent.mkdir(parents=True, exist_ok=True)
      tmp = self.path.with_suffix(".tmp")
      tmp.write_text(json.dumps({"bias_rad": self.bias, "bias_deg": round(math.degrees(self.bias), 3)}) + "\n", encoding="utf-8")
      os.replace(tmp, self.path)
      self._saved_bias = self.bias
    except OSError:
      pass

  def update(self, pitch: float, gps_t: float, v_ned, has_fix: bool, speed_acc: float, a_ego: float) -> None:
    """One GPS fix (call every cycle; only a new gps_t counts). pitch in rad, v_ned in m/s."""
    if gps_t == self._last_gps_t:
      return
    self._last_gps_t = gps_t
    if not has_fix or v_ned is None or len(v_ned) != 3 or not (0.0 <= speed_acc < 1.0) or abs(a_ego) > 0.5:
      return
    hs = math.hypot(v_ned[0], v_ned[1])
    if hs < MIN_SPEED:
      return
    grade = math.atan2(-v_ned[2], hs)
    if abs(grade) > math.radians(8.0) or not math.isfinite(pitch):
      return
    self.samples += 1
    k = max(1.0 / self.samples, 1.0 / BIAS_TAU_S)
    self.bias += k * ((pitch - grade) - self.bias)
    now = self.clock()
    if self.ready and now - self._saved_at > BIAS_SAVE_S and (self._saved_bias is None or abs(self.bias - self._saved_bias) > math.radians(0.05)):
      self._saved_at = now
      self._save()


class GpsReader:
  """Latest gpsLocation for plannerd, on its own SubMaster: GPS never counts toward the plan's valid flag."""

  def __init__(self):
    self._sm = None

  def read(self):
    """(logMonoTime, vNED, hasFix, speedAccuracy) of the newest fix, or None."""
    if self._sm is None:
      import openpilot.cereal.messaging as messaging
      self._sm = messaging.SubMaster(['gpsLocation'])
    self._sm.update(0)
    if not self._sm.seen['gpsLocation']:
      return None
    g = self._sm['gpsLocation']
    return (self._sm.logMonoTime['gpsLocation'], list(g.vNED), bool(g.hasFix), float(g.speedAccuracy))


def lead_blocks(v_ego: float, v_cap: float, present: bool, d_rel: float, v_lead: float) -> bool:
  """A lead we're near or would close on while coasting up to the cap."""
  if not present:
    return False
  if d_rel < v_ego * LEAD_GAP_S + LEAD_GAP_M:
    return True
  closing = v_cap - v_lead
  return closing > 0.5 and (d_rel - v_ego * LEAD_GAP_S) / closing < LEAD_CLOSE_S


class DownhillCoast:
  def __init__(self, dt: float, bias: PitchBias | None = None, clock=time.monotonic):
    self.dt = dt
    self.clock = clock
    self.bias = bias if bias is not None else PitchBias()
    self.active = False
    self.grade = 0.0               # rad, filtered, positive uphill
    self.a_natural = 0.0
    self._grade_init = False
    self._lead_clear_t = -1e9
    self._lockout = False          # driver lowered the set speed / pressed gas: off until back at the set speed
    self._prev_v_set = 0.0
    self.enabled_cfg = True
    self.pct = 10.0
    self._cfg_t = -1e9
    self.reason = "off"

  def refresh_config(self) -> None:
    now = self.clock()
    if now - self._cfg_t < CONFIG_REFRESH_S:
      return
    self._cfg_t = now
    cfg = apex.load_config()
    self.enabled_cfg = bool(cfg.get("downhill_coast", True))
    try:
      self.pct = min(20.0, max(0.0, float(cfg.get("downhill_coast_pct", 10.0))))
    except (TypeError, ValueError):
      self.pct = 10.0

  def lock_out(self) -> None:
    """Back from a fallback: stock was braking to the set speed, so stay stock until there (never start on its own)."""
    self.active = False
    self._lockout = True

  def _set(self, active: bool, reason: str) -> None:
    if active != self.active:
      try:
        from openpilot.common.swaglog import cloudlog
        cloudlog.info(f"apex coast: {'on' if active else 'off'} ({reason}), grade {math.degrees(self.grade):.1f} deg, cap +{self.pct:.0f}%")
      except Exception:
        pass
    self.active = active
    self.reason = reason

  def update(self, *, long_enabled: bool, v_ego: float, a_ego: float, v_set: float, v_plan: float,
             pitch: float | None, gps=None, lead_present: bool = False, lead_d: float = 0.0, lead_v: float = 0.0,
             gas_pressed: bool = False, sla_lowering: bool = False, force_decel: bool = False) -> float | None:
    """Cruise target accel while coasting, None for stock cruise.

    v_set: the set speed the planner holds (m/s, wheel speed), v_plan: the planner's own speed.
    gps: (t, vNED, hasFix, speedAccuracy) of the latest gpsLocation, or None.
    """
    self.refresh_config()
    if pitch is not None and math.isfinite(pitch):
      if gps is not None:
        self.bias.update(pitch, *gps, a_ego)
      grade = pitch - self.bias.bias
      if not self._grade_init:
        self.grade, self._grade_init = grade, True
      else:
        self.grade += (self.dt / (PITCH_TAU_S + self.dt)) * (grade - self.grade)
    else:
      self._grade_init = False

    v_set_lowered = v_set < self._prev_v_set - 0.1
    self._prev_v_set = v_set
    v_cap = v_set * (1.0 + self.pct / 100.0)
    self.a_natural = max(COAST_A_MIN, natural_accel(v_ego, self.grade))

    now = self.clock()
    if lead_blocks(v_ego, v_cap, lead_present, lead_d, lead_v):
      self._lead_clear_t = now
    lead_near = now - self._lead_clear_t < LEAD_HOLD_S

    if not long_enabled or force_decel or not self.enabled_cfg or self.pct <= 0.0 or not (0.0 < v_set < 50.0):
      self._lockout = False
      self._set(False, "off")
      return None
    if gas_pressed or v_set_lowered:
      self._lockout = True
    if self._lockout and v_ego <= v_set + 0.3 and not gas_pressed:
      self._lockout = False

    if self._lockout:
      why = "driver"
    elif not self._grade_init or not self.bias.ready:
      why = "no grade"
    elif v_ego < MIN_SPEED:
      why = "slow"
    elif lead_near:
      why = "lead"
    elif sla_lowering:
      why = "sla"
    else:
      why = ""

    if why:
      self._set(False, why)
      return None
    if not self.active:
      if self.a_natural >= ENTER_A and v_ego >= v_set - 0.3:
        self._set(True, "downhill")
      else:
        return None
    elif v_ego <= v_set + EXIT_MARGIN and self.a_natural < ENTER_A:
      self._set(False, "at set speed")
      return None

    # neither pedal between the set speed and the cap: stock below the set speed (gravity if that's more), the cap's
    # hold above it, and a taper at both edges. Over the cap it brakes no harder than stock cruise (-0.5).
    out = min(max(self.a_natural, v_set - v_plan), v_cap - v_plan)
    return float(max(out, min(CRUISE_A_MIN, self.a_natural)))
