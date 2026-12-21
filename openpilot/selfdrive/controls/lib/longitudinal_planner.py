#!/usr/bin/env python3
import numpy as np

from openpilot import apex
from openpilot.apex.brake_light_shm import FollowPublisher
from openpilot.apex.downhill_coast import DownhillCoast, GpsReader
from openpilot.apex.fallback import Fallback
from openpilot.apex.sla import SpeedLimitAssist
from openpilot.apex.sla.shm import drain_sla_buttons
import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN, target=None):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX) if target is None else np.clip(target, ACCEL_MIN, ACCEL_MAX)  # apex: coast
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    self._apex_follow_pub = FollowPublisher()  # apex: publish follow distance for 3D HUD guide bar
    self._apex_sla = SpeedLimitAssist() if apex.SLA_ENABLED else None  # apex: Funnypilot exact SLA
    self._is_metric = False
    self._apex_cluster = apex.ClusterSpeed(dt)  # apex: hold the speed the dash shows
    # apex: keep the peace, an add-on that fails drops to stock openpilot and comes back once it runs again (apex/fallback.py)
    self._apex_fb_sla = Fallback("speed limit assist", on_resume=self._apex_restart_sla)
    self._apex_fb_dash = Fallback("dash speed match")
    self._apex_fb_follow = Fallback("follow distance HUD")
    self._apex_coast = DownhillCoast(dt)  # apex: downhill coast, up to 10% over the set speed instead of braking
    self._apex_gps = GpsReader()
    self._apex_fb_coast = Fallback("downhill coast", on_resume=lambda: self._apex_coast.lock_out())

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if 0.0 < sm['carState'].vCruise < V_CRUISE_UNSET:  # apex: exactly the MAX box's number
      v_cruise = self._apex_fb_dash.run(apex.displayed_set_speed, v_cruise_kph, self._is_metric, fallback=v_cruise)
    cluster_ratio = self._apex_fb_dash.run(self._apex_cluster.update, v_ego, sm['carState'].vEgoCluster, fallback=1.0)
    # apex: Funnypilot exact Speed Limit Assist (predictive ramp + pre-zone coast-only gas gate)
    sla_gas_gate = False
    sla_lowering = False
    if self._apex_sla is not None:
      sla_target = self._apex_fb_sla.run(
        lambda **kw: self._apex_sla.update(**kw),  # looked up per call: a retry may have replaced the SLA
        long_enabled=bool(sm['selfdriveState'].enabled and self.CP.openpilotLongitudinalControl),
        v_ego=v_ego,
        a_ego=sm['carState'].aEgo,
        v_cruise_kph=sm['carState'].vCruise,
        is_metric=self._is_metric,
        button_events=sm['carState'].buttonEvents,
        fallback=V_CRUISE_UNSET,  # SLA stops writing its state, so card's set speed stays where SLA left it
      )
      if sla_target < V_CRUISE_UNSET and sla_target > 0.0:
        sla_lowering = sla_target < v_cruise - 0.1
        v_cruise = min(v_cruise, sla_target)
      sla_gas_gate = bool(self._apex_sla.gas_gate_active) and not self._apex_fb_sla.tripped
    v_cruise /= cluster_ratio  # apex: dash-speed target -> wheel speed
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t = apex.long_lookahead(self.CP) + DT_MDL  # apex: the K5's brakes answer late, look further ahead
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    coast_target = self._apex_fb_coast.run(self._apex_coast_update, sm, v_ego, v_cruise, sla_lowering or sla_gas_gate,
                                           fallback=None)  # apex: None is stock cruise
    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min,
                                     target=coast_target)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    if coast_target is not None and output_a_target_e2e >= 0.0:  # apex: coasting, the model isn't asking to slow either
      output_a_target_e2e = max(output_a_target_e2e, self.a_cruise)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    if sla_gas_gate:  # apex: SLA pre-zone gas gate is throttle-only (coast, never brake)
      output_a_target = min(output_a_target, 0.0)
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0
    # apex: publish held follow distance + lead distance for 3D road-projected follow guide bar
    self._apex_fb_follow.run(self._apex_publish_follow, sm, personality, v_ego)

  def _apex_coast_update(self, sm, v_ego, v_cruise, sla_lowering):
    o = sm['carControl'].orientationNED
    lead = sm['radarState'].leadOne
    return self._apex_coast.update(
      long_enabled=bool(sm['selfdriveState'].enabled and self.CP.openpilotLongitudinalControl
                        and sm['controlsState'].longControlState != LongCtrlState.off),
      v_ego=v_ego, a_ego=sm['carState'].aEgo, v_set=v_cruise, v_plan=self.v_desired_filter.x,
      pitch=float(o[1]) if len(o) == 3 else None, gps=self._apex_gps.read(),
      lead_present=bool(lead.present), lead_d=float(lead.dRel), lead_v=float(lead.vLead),
      gas_pressed=bool(sm['carState'].gasPressed), sla_lowering=sla_lowering,
      force_decel=bool(sm['controlsState'].forceDecel))

  def _apex_restart_sla(self):
    # back from a fallback: a fresh SLA, which asks again before it takes the set speed (never on its own),
    # and doesn't replay button presses from while it was down
    sla = SpeedLimitAssist()
    sla._btn_ring_seq, _ = drain_sla_buttons(0)
    self._apex_sla = sla

  def _apex_publish_follow(self, sm, personality, v_ego):
    lead_one = sm['radarState'].leadOne
    self._apex_follow_pub.publish(
      apex.desired_follow_distance(v_ego, personality),
      apex.follow_time(personality, v_ego),
      bool(lead_one.present),
      float(lead_one.dRel) if lead_one.present else 0.0,
    )

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)
