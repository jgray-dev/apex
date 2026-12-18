import math
import time
import numpy as np
from collections import deque

from openpilot import apex
from openpilot.apex.fallback import Fallback
from openpilot.apex.lateral import (
  BumpDamper,
  EpsTorqueGovernor,
  LatHandback,
  PREVIEW_TIME,
  SteeringMotionCredit,
  motion_credit,
  transfer_motion_credit,
)
from openpilot.cereal import log
from opendbc.car.lateral import FRICTION_THRESHOLD, get_friction
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.common.pid import PIDController

# At higher speeds (25+mph) we can assume:
# Lateral acceleration achieved by a specific car correlates to
# torque applied to the steering rack. It does not correlate to
# wheel slip, or to speed.

# This controller applies torque to achieve desired lateral
# accelerations. To compensate for the low speed effects the
# proportional gain is increased at low speeds by the PID controller.
# Additionally, there is friction in the steering wheel that needs
# to be overcome to move it at all, this is compensated for too.

KP = 0.8
KI = 0.15

INTERP_SPEEDS = [1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 30]
KP_INTERP = [250, 120, 65, 30, 11.5, 5.5, 3.5, 2.0, KP]

LP_FILTER_CUTOFF_HZ = 1.2
JERK_LOOKAHEAD_SECONDS = 0.19
JERK_GAIN = 0.3
LAT_ACCEL_REQUEST_BUFFER_SECONDS = 1.0
INTEGRATOR_BLEED_TAU = 1.0  # apex: bleed PID integrator during sustained driver override
VERSION = 1

class LatControlTorque(LatControl):
  def __init__(self, CP, CI, dt):
    super().__init__(CP, CI, dt)
    self.torque_params = CP.lateralTuning.torque.as_builder()
    self.torque_from_lateral_accel = CI.torque_from_lateral_accel()
    self.lateral_accel_from_torque = CI.lateral_accel_from_torque()
    self.pid = PIDController([INTERP_SPEEDS, KP_INTERP], KI, rate=1/self.dt)
    self.update_limits()
    self.steering_angle_deadzone_deg = self.torque_params.steeringAngleDeadzoneDeg
    self.lat_accel_request_buffer_len = int(LAT_ACCEL_REQUEST_BUFFER_SECONDS / self.dt)
    self.lat_accel_request_buffer = deque([0.] * self.lat_accel_request_buffer_len , maxlen=self.lat_accel_request_buffer_len)
    self.lookahead_frames = int(JERK_LOOKAHEAD_SECONDS / self.dt)
    self.jerk_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * LP_FILTER_CUTOFF_HZ), self.dt)
    # apex: Funnypilot 3.7.14 lateral filter pipeline (keeps live-learned latAccelFactor)
    self._bump_damper = BumpDamper(self.dt)
    self._motion_credit = SteeringMotionCredit()
    self._handback = LatHandback(self.dt)
    self._eps_governor = EpsTorqueGovernor(self.dt)
    self._override_scale = 1.0
    self._apex_filters_on = apex.LATERAL_FILTERS_ENABLED
    self.apex_filters = self._apex_filters_on  # the filters run this frame
    self._apex_fallback = Fallback("steering filters (torque controller)", on_resume=self._apex_reset_filters)

  def _apex_reset_filters(self):
    # back from a fallback: the filters start neutral, from where the stock controller is
    self._bump_damper.reset()
    self._motion_credit.reset()
    self._handback.reset()
    self._eps_governor.reset()
    self._override_scale = 1.0

  def reset(self):
    super().reset()
    self.pid.reset()
    if self._apex_filters_on:
      self._motion_credit.reset()

  def update_torque_parameters(self, latAccelFactor, latAccelOffset, friction):
    self.torque_params.latAccelFactor = latAccelFactor
    self.torque_params.latAccelOffset = latAccelOffset
    self.torque_params.friction = friction
    self.update_limits()

  def update_limits(self):
    self.pid.set_limits(self.lateral_accel_from_torque(self.steer_max, self.torque_params),
                        self.lateral_accel_from_torque(-self.steer_max, self.torque_params))

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay, calibrated_pose=None):
    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = VERSION
    now = time.monotonic()
    measured_curvature = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
    future_desired_lateral_accel = desired_curvature * CS.vEgo ** 2
    self.lat_accel_request_buffer.append(future_desired_lateral_accel)
    args = (pid_log, now, active, CS, VM, params, steer_limited_by_safety, curvature_limited, lat_delay, calibrated_pose,
            measured_curvature, future_desired_lateral_accel)
    self.apex_filters = self._apex_filters_on and self._apex_fallback.ready()
    if not self.apex_filters:
      return self._update(*args)
    try:
      out = self._update(*args)
      if not math.isfinite(out[0]):
        raise ValueError(f"non-finite steering torque {out[0]}")
      self._apex_fallback.ok()
      return out
    except Exception as e:
      # apex: keep the peace, a failing filter hands steering to the stock torque controller until it runs again
      self.apex_filters = False
      self._apex_fallback.trip(e)
      pid_log = log.ControlsState.LateralTorqueState.new_message()
      pid_log.version = VERSION
      return self._update(pid_log, *args[1:])

  def _update(self, pid_log, now, active, CS, VM, params, steer_limited_by_safety, curvature_limited, lat_delay, calibrated_pose,
              measured_curvature, future_desired_lateral_accel):
    measurement = measured_curvature * CS.vEgo ** 2

    roll_compensation = params.roll * ACCELERATION_DUE_TO_GRAVITY
    curvature_deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), CS.vEgo, 0.0))
    lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2

    delay_frames = int(np.clip(lat_delay / self.dt + 1, 1, self.lat_accel_request_buffer_len))
    expected_lateral_accel = self.lat_accel_request_buffer[-delay_frames]
    setpoint = expected_lateral_accel
    error = setpoint - measurement
    raw_measurement = measurement

    # apex: bump / weight-transfer damper on calibrated IMU pitch-rate spikes
    damp = 1.0
    friction_credit = 0.0
    if self.apex_filters:
      pitch_rate_deg = math.degrees(calibrated_pose.angular_velocity.pitch) if calibrated_pose is not None else 0.0
      damp = self._bump_damper.update(pitch_rate_deg)
      if damp < 1.0:
        measurement = setpoint + damp * (measurement - setpoint)
        error = setpoint - measurement

      # apex: signed wheel-motion credit (handles K5's unsigned SAS_Speed)
      wheel_rate = self._motion_credit.observe(CS.steeringAngleDeg, now)
      measured_rate = -VM.calc_curvature(math.radians(wheel_rate), CS.vEgo, 0.0) * CS.vEgo ** 2
      preview_frames = min(int(PREVIEW_TIME / self.dt), delay_frames - 1)
      reference_travel = self.lat_accel_request_buffer[-delay_frames + preview_frames] - setpoint
      motion_enabled = active and not (
        CS.steeringPressed or self._handback.soft_integrator or self._bump_damper.active or
        self._eps_governor.driver_limited or curvature_limited
      )
      motion_scale = self._motion_credit.correction_scale(
        error, measured_rate, reference_travel, preview_frames * self.dt, CS.vEgo, enabled=motion_enabled
      )
      friction_error = error
      error *= motion_scale
    else:
      friction_error = error
      measured_rate = 0.0
      preview_frames = 0
      reference_travel = 0.0
      motion_enabled = False

    lookahead_idx = int(np.clip(-delay_frames + self.lookahead_frames, -self.lat_accel_request_buffer_len+1, -2))
    raw_lateral_jerk = (self.lat_accel_request_buffer[lookahead_idx+1] - self.lat_accel_request_buffer[lookahead_idx-1]) / (2 * self.dt)
    desired_lateral_jerk = self.jerk_filter.update(raw_lateral_jerk)
    gravity_adjusted_future_lateral_accel = future_desired_lateral_accel - roll_compensation
    ff = gravity_adjusted_future_lateral_accel
    # latAccelOffset corrects roll compensation bias from device roll misalignment relative to car roll
    ff -= self.torque_params.latAccelOffset
    friction_input_raw = friction_error + damp * JERK_GAIN * desired_lateral_jerk
    if self.apex_filters:
      friction_credit = motion_credit(
        friction_input_raw, measured_rate, reference_travel,
        preview_frames * self.dt, CS.vEgo, enabled=motion_enabled,
      )
      if friction_input_raw * friction_error > 0.0:
        friction_credit = max(friction_credit, self._motion_credit.credit)
      friction_input = transfer_motion_credit(friction_input_raw, friction_input_raw, friction_credit)
      friction_credit = abs(friction_input_raw - friction_input)
    else:
      friction_input = friction_input_raw
    ff += get_friction(friction_input, lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params)

    if not active:
      output_torque = 0.0
      pid_log.active = False
      self._override_scale = 1.0
      if self.apex_filters:
        self._handback.reset()
        self._eps_governor.reset()
        self._bump_damper.reset()
    else:
      # do error correction in lateral acceleration space, convert at end to handle non-linear torque responses correctly
      pid_log.error = float(error)

      if self.apex_filters:
        self._override_scale = self._handback.update(CS.steeringPressed, setpoint, raw_measurement, CS.steeringTorque)
        if self._handback.engaged:
          self.pid.i *= (1.0 - self.dt / INTEGRATOR_BLEED_TAU)
        freeze_integrator = (
          steer_limited_by_safety or CS.steeringPressed or CS.vEgo < 5 or
          self._eps_governor.driver_limited or self._bump_damper.active or
          self._handback.soft_integrator or self._motion_credit.credit > 0.001 or friction_credit > 0.001
        )
      else:
        self._override_scale = 1.0
        freeze_integrator = steer_limited_by_safety or CS.steeringPressed or CS.vEgo < 5

      output_lataccel = self.pid.update(pid_log.error, speed=CS.vEgo, feedforward=ff, freeze_integrator=freeze_integrator)
      output_torque = self.torque_from_lateral_accel(output_lataccel, self.torque_params)

      if self.apex_filters:
        output_torque *= self._override_scale
        # apex: EPS torque governor (K5 classic-CAN hardware mirror + damped recovery), LAST in torque chain
        output_torque = -self._eps_governor.update(-output_torque, CS.steeringTorque)

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      pid_log.output = float(-output_torque) # TODO: log lat accel?
      pid_log.actualLateralAccel = float(raw_measurement)
      pid_log.desiredLateralAccel = float(setpoint)
      pid_log.desiredLateralJerk = float(desired_lateral_jerk)
      pid_log.saturated = bool(self._check_saturation(
        self.steer_max - abs(output_torque) < 1e-3 or (self.apex_filters and self._eps_governor.driver_limited),
        CS, steer_limited_by_safety, curvature_limited,
      ))

    # TODO left is positive in this convention
    return -output_torque, 0.0, pid_log
