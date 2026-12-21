#!/usr/bin/env python3
import math
import time
from numbers import Number

from openpilot import apex
from openpilot.apex.lateral import BlinkerPauseLateral, KnotFilter, LatSmoother
from openpilot.apex.lateral.resume_shm import ResumePublisher
from openpilot.apex.fallback import Fallback
from openpilot.apex.mads import read_mads_state
from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, DT_MDL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, get_curvature_from_plan, MAX_CURVATURE
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance'], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    # apex: Funnypilot 3.7.14 KnotFilter + LatSmoother, ModelSettle blinker pause, 0.3s soft ramp, BrakeAssist
    self.knot_filter = KnotFilter(enabled=apex.LATERAL_FILTERS_ENABLED)
    self.lat_smooth = LatSmoother()
    self.blinker_pause = BlinkerPauseLateral()
    self.apex_ramp = apex.TorqueRamp(DT_CTRL, ramp_s=apex.SOFT_ENGAGE_RAMP_S)
    self.apex_brake = apex.BrakeAssist(DT_CTRL)
    self.apex_brake_release = apex.BrakeRelease(DT_CTRL)
    self.lat_armed = False  # steering is turned on, though it may be paused right now
    # apex: keep the peace, an add-on that fails drops to stock openpilot and comes back once it runs again
    # (apex/fallback.py). Each on_resume lines the feature's state up with what stock was doing, so it picks up smoothly
    self.apex_fb_blinker = Fallback("blinker steering pause", on_resume=self.blinker_pause.reset)
    self.apex_resume_pub = ResumePublisher()  # apex: the ui's steering resume meter after the blinker
    self.apex_fb_resume_meter = Fallback("steering resume meter")
    self.apex_fb_curvature = Fallback("steering filters (curvature)", on_resume=self._apex_resume_curvature)
    self.apex_fb_brake = Fallback("brake assist", on_resume=lambda: self.apex_brake._reset(self.sm['carState'].aEgo))
    self.apex_fb_brake_release = Fallback("brake release", on_resume=self.apex_brake_release.reset)

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if isinstance(self.LaC, LatControlTorque):
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    # apex: MADS allows lateral independently of longitudinal (CC.enabled),
    # gated strictly on live selfdriveState + fresh selfdrived shm + live/valid modelV2
    sd_alive = bool(self.sm.alive['selfdriveState'])
    model_ok = bool(self.sm.alive['modelV2'] and self.sm.valid['modelV2'])
    mads = read_mads_state() if apex.MADS_ENABLED else None
    if mads is not None and mads.ts > 0.0 and not mads.feature_enabled:
      lat_base = bool(self.sm['selfdriveState'].active) and sd_alive and model_ok
    elif apex.MADS_ENABLED:
      lat_base = bool(mads is not None and mads.ts > 0.0 and mads.active) and sd_alive and model_ok
    else:
      lat_base = bool(self.sm['selfdriveState'].active) and sd_alive and model_ok
    self.lat_armed = lat_base or bool(mads is not None and mads.enabled)
    lat_wanted = lat_base and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                 (not standstill or self.CP.steerAtStandstill)
    now_mono = time.monotonic()
    blinker_paused = self.apex_fb_blinker.run(
      self.blinker_pause.update,
      CS,
      lane_changing=model_v2.meta.laneChangeState == LaneChangeState.laneChangeStarting,
      model=model_v2,
      now=now_mono,
      received=self.sm.recv_time['modelV2'],
      stamp=self.sm.logMonoTime['modelV2'],
      valid=self.sm.valid['modelV2'],
      measured_curvature=self.curvature,
      fallback=False,  # stock openpilot: the blinker never pauses steering (the driver can always override)
    ) if lat_wanted else (self.blinker_pause.reset() or False)
    CC.latActive = bool(lat_wanted and not blinker_paused)
    self.apex_fb_resume_meter.run(self._apex_publish_resume)
    if blinker_paused:
      self.apex_ramp.after_pause()
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
      self.knot_filter.reset()
      self.lat_smooth.reset(self.curvature)
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))
    if apex.BRAKE_ASSIST_ENABLED:  # apex: K5 lag-aware closed-loop brake verification
      actuators.accel = float(self.apex_fb_brake.run(
        self.apex_brake.update,
        actuators.accel, CS.aEgo, CS.vEgo, bool(CC.longActive),
        bool(CS.gasPressed or CS.brakePressed),
        self.LoC.long_control_state == car.CarControl.Actuators.LongControlState.stopping,
        fallback=actuators.accel,
      ))
    # apex: ease off the brakes gradually instead of dropping them when the lead pulls away
    actuators.accel = float(self.apex_fb_brake_release.run(
      self.apex_brake_release.update, actuators.accel, bool(CC.longActive), CS.vEgo, bool(CS.gasPressed or CS.brakePressed),
      fallback=actuators.accel,
    ))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    lat_delay = self.sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    elif CC.latActive and apex.LATERAL_FILTERS_ENABLED:
      new_desired_curvature = self.apex_fb_curvature.run(self._apex_filtered_curvature, model_v2, lat_delay, CS.vEgo, now_mono,
                                                         fallback=model_v2.action.desiredCurvature)
    else:
      new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)

    actuators.curvature = self.desired_curvature
    # apex: no integrator windup while the ramp holds torque back
    steer_limited = self.steer_limited_by_safety or self.apex_ramp.scale < 1.0
    if isinstance(self.LaC, LatControlTorque):
      steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                       steer_limited, self.desired_curvature,
                                                       curvature_limited, lat_delay,
                                                       calibrated_pose=self.calibrated_pose)
    else:
      steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                       steer_limited, self.desired_curvature,
                                                       curvature_limited, lat_delay)
    # apex: soft engage ramp + 10->0 mph low-speed torque taper
    ramp_scale = self.apex_ramp.update(CC.latActive)
    taper_scale = apex.torque_taper_scale(CS.vEgo)
    actuators.torque = float(steer * ramp_scale * taper_scale)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def _apex_publish_resume(self):
    bp = self.blinker_pause
    live = not self.apex_fb_blinker.tripped  # pause broken (stock: no pause): no window, no meter
    self.apex_resume_pub.publish(bp.resume_active and live, bp.resume_fill, bp.resume_conf, bp.resumed_at if live else None)

  def _apex_resume_curvature(self):
    # start the filters from the curvature being commanded right now
    self.knot_filter.reset()
    self.lat_smooth.reset(self.desired_curvature)

  def _apex_filtered_curvature(self, model_v2, lat_delay, v_ego, now_mono):
    new_knot = bool(self.sm.updated['modelV2'])
    next_est = self._model_lookahead_curv(model_v2, lat_delay, v_ego) if new_knot else None
    model_curv = model_v2.action.desiredCurvature
    if new_knot:
      model_curv = self.knot_filter.update(model_curv, v_ego)
    curvature = float(self.lat_smooth.update(model_curv, new_knot, now_mono, next_est))
    if new_knot:
      self.knot_filter.set_prediction(next_est)
    return curvature

  def _model_lookahead_curv(self, model_v2, lat_delay, vego):
    # apex: where the next model action should be, for KnotFilter & LatSmoother. Take only the change from the plan:
    # OP 1.0's model has a steering output of its own, and it sits a steady offset away from the plan. Predicting the
    # plan's absolute curvature made KnotFilter treat that offset as noise and hold the command ~0.15 m/s^2 off the model
    try:
      yaws = model_v2.orientation.z
      yaw_rates = model_v2.orientationRate.z
      if len(yaws) < len(ModelConstants.T_IDXS) or len(yaw_rates) < 1:
        return None
      now, ahead = (get_curvature_from_plan(yaws, yaw_rates, ModelConstants.T_IDXS, vego, lat_delay + n * DT_MDL) for n in (1.5, 2.5))
      c = float(model_v2.action.desiredCurvature + ahead - now)
      return c if math.isfinite(c) and abs(c) <= MAX_CURVATURE else None
    except Exception:
      return None

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = self.lat_armed  # apex: never from CC.enabled, ACC alone must not look like steering
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    # apex: update steer_limited_by_safety whenever CC.latActive is True (fixes stale latch in MADS lateral-only)
    if CC.latActive:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2
    else:
      self.steer_limited_by_safety = False

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
