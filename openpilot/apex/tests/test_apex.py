"""Comprehensive test suite for Apex (runs cleanly on host Python without C++ build)."""
from __future__ import annotations

import asyncio
import json
import math
import os
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

REPO = Path(__file__).resolve().parents[3]
for p in (str(REPO), str(REPO / "opendbc_repo"), str(REPO / "jetlink_repo")):
  if p not in sys.path:
    sys.path.insert(0, p)

from openpilot import apex
from openpilot.apex.lateral import (
  BumpDamper,
  EpsTorqueGovernor,
  KnotFilter,
  LatHandback,
  LatSmoother,
  ModelSettle,
  SteeringMotionCredit,
)


class _DummyEnum:
  def __init__(self, raw: int, name: str = ""):
    self.raw = raw
    self._name = name

  def __str__(self) -> str:
    return self._name or str(self.raw)


class TestApexCorePrimitives(unittest.TestCase):
  def test_torque_taper_scale(self):
    self.assertEqual(apex.torque_taper_scale(0.0), 0.0)
    self.assertEqual(apex.torque_taper_scale(-2.0), 0.0)
    self.assertEqual(apex.torque_taper_scale(float("nan")), 0.0)
    self.assertAlmostEqual(apex.torque_taper_scale(5.0 / 2.2369362920544), 0.5, places=3)
    self.assertEqual(apex.torque_taper_scale(10.0 / 2.2369362920544), 1.0)
    self.assertEqual(apex.torque_taper_scale(30.0), 1.0)

  def test_soft_engage_ramp_0_3s(self):
    ramp = apex.TorqueRamp(0.01, ramp_s=0.30)
    for _ in range(15):
      ramp.update(True)
    self.assertAlmostEqual(ramp.scale, 0.5, places=2)
    for _ in range(20):
      ramp.update(True)
    self.assertAlmostEqual(ramp.scale, 1.0, places=6)
    self.assertEqual(ramp.update(False), 0.0)

  def test_brake_assist_lag_aware_and_bounded(self):
    ba = apex.BrakeAssist(0.01)
    # During initial 0.30 s hydraulic dead-time, zero extra boost should be added
    for _ in range(30):
      out = ba.update(-1.5, a_ego=0.0, v_ego=20.0, active=True, pedal=False, stopping=False)
    self.assertAlmostEqual(out, -1.5, places=3)
    self.assertAlmostEqual(ba.boost, 0.0, places=3)

    # Sustained 50% shortfall (-2.0 asked, -1.0 delivered) -> boost builds smoothly, capped at -0.6 extra
    for _ in range(300):
      out = ba.update(-2.0, a_ego=-1.0, v_ego=20.0, active=True, pedal=False, stopping=False)
    self.assertLess(out, -2.5)
    self.assertGreaterEqual(out, -2.601)
    self.assertGreaterEqual(ba.boost, -0.601)

    # Low-speed fade below 3.0 m/s keeps final stops smooth
    out_slow = ba.update(-2.0, a_ego=-1.0, v_ego=0.5, active=True, pedal=False, stopping=False)
    self.assertGreater(out_slow, out)

    # Pedal press resets boost immediately
    out_pedal = ba.update(-2.0, a_ego=-1.0, v_ego=20.0, active=True, pedal=True, stopping=False)
    self.assertEqual(out_pedal, -2.0)
    self.assertEqual(ba.boost, 0.0)

    # Never exceeds ACCEL_MIN (-3.5)
    for _ in range(300):
      out_hard = ba.update(-3.2, a_ego=-1.0, v_ego=20.0, active=True, pedal=False, stopping=False)
    self.assertGreaterEqual(out_hard, -3.5)

  def test_blinker_resume_ramp_1_5s(self):
    ramp = apex.TorqueRamp(0.01)
    ramp.after_pause()
    ramp.update(False)
    for _ in range(75):
      ramp.update(True)
    self.assertAlmostEqual(ramp.scale, 0.5, places=2)
    for _ in range(80):
      ramp.update(True)
    self.assertEqual(ramp.scale, 1.0)
    ramp.update(False)  # the next plain engage is quick again
    for _ in range(31):
      ramp.update(True)
    self.assertEqual(ramp.scale, 1.0)

  def test_follow_distances(self):
    # 14 m/s: funnypilot's exact 1.25 / 1.60 / 2.05, and 32% closer from 27 m/s on
    for personality, t in ((0, 1.25), (1, 1.60), (2, 2.05)):
      self.assertAlmostEqual(apex.follow_time(personality, 14.0), t)
      self.assertAlmostEqual(apex.follow_time(personality, 20.5), t * 0.84)
      self.assertAlmostEqual(apex.follow_time(personality, 27.0), t * 0.68)
      self.assertAlmostEqual(apex.follow_time(personality, 40.0), t * 0.68)
      # the gap itself never shrinks while speeding up
      gaps = [apex.desired_follow_distance(v, personality) for v in np.arange(0.0, 45.0, 0.1)]
      self.assertTrue(np.all(np.diff(gaps) > 0.0))
    # City speeds (<= 4 m/s): +0.35 s cushion
    self.assertAlmostEqual(apex.follow_time(0, 2.0), 1.60)
    self.assertAlmostEqual(apex.follow_time(1, 2.0), 1.95)
    self.assertAlmostEqual(apex.follow_time(2, 2.0), 2.40)
    # Midpoint (9 m/s): +0.175 s
    self.assertAlmostEqual(apex.follow_time(1, 9.0), 1.775)
    # DynamicEnum-like object never crashes
    self.assertAlmostEqual(apex.follow_time(_DummyEnum(2, "relaxed"), 14.0), 2.05)
    # Jerk factors
    self.assertEqual(apex.jerk_factor(0), 0.5)
    self.assertEqual(apex.jerk_factor(1), 1.0)
    self.assertEqual(apex.jerk_factor(2), 2.0)
    # Stopped gap = 4.5 m default (configurable via /data/apex/config.json stop_distance_m)
    apex._stop_dist_cache = (0.0, apex.STOP_DISTANCE_TARGET)
    self.assertAlmostEqual(apex.stop_distance_m(), 4.5)
    self.assertAlmostEqual(apex.stop_distance_extra_m(), -1.5)
    self.assertAlmostEqual(apex.desired_follow_distance(0.0, 1), 4.5)
    with tempfile.TemporaryDirectory() as td:
      cfg_path = Path(td) / "config.json"
      cfg_path.write_text('{"stop_distance_m": 5.2}\n')
      with mock.patch.object(apex, "CONFIG_PATH", cfg_path):
        apex._stop_dist_cache = (0.0, apex.STOP_DISTANCE_TARGET)
        self.assertAlmostEqual(apex.stop_distance_m(), 5.2)
        self.assertAlmostEqual(apex.stop_distance_extra_m(), -0.8)
    apex._stop_dist_cache = (0.0, apex.STOP_DISTANCE_TARGET)


class TestLateralFilters(unittest.TestCase):
  def test_knot_filter_keeps_the_action_when_the_plan_disagrees(self):
    """OP 1.0's steering output and its plan differ by a steady offset: the command must follow the steering output."""
    try:
      from openpilot.selfdrive.controls.controlsd import Controls
      from openpilot.selfdrive.modeld.constants import ModelConstants
    except ImportError as e:
      self.skipTest(f"needs the comma: {e}")
    v, action, plan = 30.0, 0.0010, 0.0013
    model = types.SimpleNamespace(action=types.SimpleNamespace(desiredCurvature=action),
                                  orientation=types.SimpleNamespace(z=[plan * v * t for t in ModelConstants.T_IDXS]),
                                  orientationRate=types.SimpleNamespace(z=[plan * v] * len(ModelConstants.T_IDXS)))
    kf = KnotFilter(enabled=True)
    for _ in range(50):
      out = kf.update(action, v)
      kf.set_prediction(Controls._model_lookahead_curv(None, model, 0.3, v))
    self.assertAlmostEqual(out, action, delta=0.01 / v**2)

  def test_knot_filter_zero_lag_and_contraction(self):
    kf = KnotFilter(enabled=True)
    self.assertEqual(kf.update(0.005, 20.0), 0.005)
    kf.set_prediction(0.006)
    # Perfectly predicted knot passes through bit-identical
    self.assertAlmostEqual(kf.update(0.006, 20.0), 0.006, places=9)
    # Unpredicted small jitter gets damped
    kf.set_prediction(0.006)
    out = kf.update(0.0065, 20.0)
    self.assertLess(out, 0.0065)
    self.assertGreater(out, 0.006)

  def test_lat_smoother_monotone_and_bounded(self):
    ls = LatSmoother()
    ls.reset(0.0)
    vals = []
    t0 = 100.0
    for i in range(5):
      v = ls.update(0.01, new_knot=(i == 0), mono_t=t0 + i * 0.01, next_curv_est=0.015)
      vals.append(v)
    self.assertTrue(all(vals[i] <= vals[i + 1] + 1e-12 for i in range(4)))
    self.assertAlmostEqual(vals[-1], 0.01, places=6)

  def test_bump_damper_motion_credit_handback_eps(self):
    bd = BumpDamper(0.01)
    self.assertEqual(bd.update(1.0), 1.0)
    self.assertAlmostEqual(bd.update(6.5), 0.40)
    self.assertTrue(bd.active)

    mc = SteeringMotionCredit()
    for i in range(10):
      mc.observe(float(i) * 0.5, 1.0 + i * 0.01)
    self.assertGreater(mc.rate_deg, 10.0)

    hb = LatHandback(0.01)
    for _ in range(50):
      s = hb.update(True, 1.5, 0.0, 200.0)
    self.assertTrue(hb.engaged)
    self.assertLess(s, 0.85)
    for _ in range(40):
      hb.update(False, 1.5, 0.0, 0.0)
    self.assertFalse(hb.engaged)

    gov = EpsTorqueGovernor(0.01)
    t_out = gov.update(1.0, -250.0)  # opposing driver torque shrinks allowance
    self.assertLess(t_out, 0.5)


class TestModelSettleAndBlinkerPause(unittest.TestCase):
  def _make_model(self, curv: float = 0.0, rate: float = 0.0, lc_state: str = "off"):
    return types.SimpleNamespace(
      meta=types.SimpleNamespace(laneChangeState=lc_state),
      orientationRate=types.SimpleNamespace(t=[0.0, 0.5, 1.0, 1.5], z=[rate, rate, rate, rate]),
      action=types.SimpleNamespace(desiredCurvature=curv),
    )

  def test_model_settle_requires_consistent_frames(self):
    ms = ModelSettle()
    m = self._make_model(0.0, 0.0)
    settled = []
    for i in range(22):
      t = 10.0 + i * 0.05
      settled.append(ms.update(m, now=t, received=t, stamp=int(t * 1e9), valid=True, speed=15.0, measured_curvature=0.0))
    self.assertFalse(any(settled[:10]))  # 0.5 s of agreement first
    self.assertTrue(settled[-1])

  def _pause(self):
    from openpilot.apex.lateral.blinker_pause import BlinkerPauseLateral
    bp = BlinkerPauseLateral()
    bp.refresh_config = lambda force=False: None
    bp.enabled, bp.min_speed_ms, bp.reengage_delay = True, 30.0, 0.0
    return bp

  def _drive(self, bp, model, blinker_until, t_end):
    """Blinker on until blinker_until (CarState time), then off. Returns (time steering came back, reason)."""
    cs = types.SimpleNamespace(leftBlinker=True, rightBlinker=False, vEgo=15.0)
    for i in range(int(t_end * 100)):
      t = i * 0.01
      cs.leftBlinker = t < blinker_until
      m = model(t) if callable(model) else model
      received = 10.0 + (i - i % 5) * 0.01  # model at 20 Hz, controls at 100 Hz
      if not bp.update(cs, model=m, now=10.0 + t, received=received, stamp=int(received * 1e9), valid=True, measured_curvature=0.0):
        return t, bp.release_reason
    return None, bp.release_reason

  def test_blinker_resume_is_immediate_when_the_model_already_agrees(self):
    t, reason = self._drive(self._pause(), self._make_model(0.0), blinker_until=2.0, t_end=4.0)
    self.assertEqual(reason, "model")
    self.assertAlmostEqual(t, 2.0, delta=0.06)

  def test_blinker_resume_waits_for_half_a_second_of_agreement(self):
    turning, straight = self._make_model(0.01), self._make_model(0.0)  # 0.01 * 15^2 = 2.25 m/s^2: not ready
    t, reason = self._drive(self._pause(), lambda t: turning if t < 2.2 else straight, blinker_until=2.0, t_end=4.0)
    self.assertEqual(reason, "model")
    self.assertGreaterEqual(t, 2.7 - 1e-9)
    self.assertLess(t, 2.8)

  def test_blinker_resume_gives_up_waiting_after_one_second(self):
    # 1.0 s after CarState drops the blinker, which it holds 0.5 s past the last flash
    t, reason = self._drive(self._pause(), self._make_model(0.01), blinker_until=2.0, t_end=6.0)
    self.assertEqual(reason, "timeout")
    self.assertAlmostEqual(t, 3.0, delta=0.011)

  def test_blinker_stays_paused_without_a_model(self):
    bp = self._pause()
    cs = types.SimpleNamespace(leftBlinker=True, rightBlinker=False, vEgo=15.0)
    self.assertTrue(bp.update(cs, now=1.0))
    cs.leftBlinker = False
    self.assertTrue(bp.update(cs, now=1.1))
    self.assertTrue(bp.update(cs, now=9.0))

  def test_model_settle_progress_counts_up_to_settled(self):
    ms, m = ModelSettle(), self._make_model(0.0)
    prog = []
    for i in range(14):
      t = 10.0 + i * 0.05
      done = ms.update(m, now=t, received=t, stamp=int(t * 1e9), valid=True, speed=15.0, measured_curvature=0.0)
      prog.append((ms.progress, done))
    self.assertEqual(prog[0][0], 0.0)
    self.assertAlmostEqual(prog[5][0], 0.5, places=6)
    self.assertTrue(all(b >= a for (a, _), (b, _) in zip(prog, prog[1:], strict=False)))
    self.assertTrue(all((p == 1.0) == d for p, d in prog))
    ms.update(self._make_model(0.01), now=11.0, received=11.0, stamp=int(11e9), valid=True, speed=15.0, measured_curvature=0.0)
    self.assertEqual(ms.progress, 0.0)  # a turn: back to nothing

  def _resume_trace(self, model, blinker_until=2.0, t_end=4.0):
    bp = self._pause()
    cs = types.SimpleNamespace(leftBlinker=True, rightBlinker=False, vEgo=15.0)
    out = []
    for i in range(int(t_end * 100)):
      t = i * 0.01
      cs.leftBlinker = t < blinker_until
      m = model(t) if callable(model) else model
      received = 10.0 + (i - i % 5) * 0.01
      paused = bp.update(cs, model=m, now=10.0 + t, received=received, stamp=int(received * 1e9), valid=True, measured_curvature=0.0)
      out.append((t, paused, bp.resume_active, bp.resume_fill, bp.resume_conf))
      if not paused:
        break
    return bp, out

  def test_resume_meter_never_below_the_time_and_full_on_resume(self):
    bp, out = self._resume_trace(self._make_model(0.01))  # never settles: the timeout brings it back at 3.0 s
    self.assertFalse(any(a for t, _, a, _, _ in out if t < 2.0 - 1e-9))  # hidden while the blinker is on
    half = [f for t, _, a, f, _ in out if a and abs(t - 2.5) < 0.005][0]
    self.assertAlmostEqual(half, 0.5, delta=0.02)                        # half the wait: half full, model or not
    self.assertEqual(bp.resume_fill, 1.0)
    self.assertFalse(bp.resume_active)
    self.assertIsNotNone(bp.resumed_at)
    turning, straight = self._make_model(0.01), self._make_model(0.0)
    bp, out = self._resume_trace(lambda t: turning if t < 2.05 else straight)
    shown = [(t, f, c) for t, _, a, f, c in out if a]
    self.assertTrue(shown)
    self.assertTrue(any(c > (t - 2.0) + 0.05 and f == c for t, f, c in shown))  # the model leads the clock
    self.assertTrue(all(f >= (t - 2.0) - 0.011 for t, f, _ in shown))          # never below the clock
    self.assertEqual(bp.release_reason, "model")
    bp.reset()
    self.assertFalse(bp.resume_active)
    self.assertIsNone(bp.resumed_at)

  def test_resume_meter_shm_round_trip(self):
    from openpilot.apex.lateral import resume_shm as rs
    with tempfile.TemporaryDirectory() as td:
      path = Path(td) / "resume"
      pub = rs.ResumePublisher(path)
      pub.publish(True, 0.42, 0.3, None)
      snap = rs.read_resume(path)
      self.assertTrue(snap.valid and snap.active)
      self.assertAlmostEqual(snap.fill, 0.42)
      self.assertFalse(rs.read_resume(path, max_age=-1.0).valid)  # stale: hidden
      self.assertFalse(rs.read_resume(Path(td) / "missing").valid)
    src = (REPO / "openpilot/selfdrive/controls/controlsd.py").read_text()
    self.assertIn("self.apex_fb_resume_meter.run(self._apex_publish_resume)", src)


def _lane_model(left_edge=7.0, right_edge=7.0, left_prob=0.9, right_prob=0.9):
  """Model lane lines 3.6 m apart; road edges this far past our own lane lines."""
  def line(y):
    return types.SimpleNamespace(x=[0.0, 10.0, 20.0, 30.0, 40.0, 60.0], y=[y] * 6)
  return types.SimpleNamespace(laneLines=[line(-5.4), line(-1.8), line(1.8), line(5.4)],
                               laneLineProbs=[left_prob, 0.99, 0.99, right_prob],
                               roadEdges=[line(-1.8 - left_edge), line(1.8 + right_edge)])


class TestAutoLaneChange(unittest.TestCase):
  FRAMES = 10  # 0.5 s of model frames

  def _dh(self, auto=True):
    from openpilot.cereal import log
    from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
    dh = DesireHelper(auto_lane_change=auto)
    names = {v: k for k, v in log.LaneChangeState.schema.enumerants.items()}
    st = dict(left=False, right=False, bsl=False, bsr=False, brake=False, pressed=False, torque=0.0, v=30.0, lat=True, prob=1.0,
              model=_lane_model())

    def step(n=1, **kw):
      st.update(kw)
      for _ in range(n):
        dh.update(types.SimpleNamespace(vEgo=st["v"], leftBlinker=st["left"], rightBlinker=st["right"], leftBlindspot=st["bsl"],
                                        rightBlindspot=st["bsr"], brakePressed=st["brake"], steeringPressed=st["pressed"],
                                        steeringTorque=st["torque"]), st["lat"], st["prob"], model=st["model"])
      return {int(log.Desire.none): "", int(log.Desire.laneChangeLeft): "left", int(log.Desire.laneChangeRight): "right"}[int(dh.desire)]
    step.state = lambda: names[int(dh.lane_change_state)]
    step(n=self.FRAMES)  # driving along first: the lane check has the last 0.5 s of model frames, as on the road
    return step

  def test_starts_half_a_second_after_the_blinker(self):
    for side in ("left", "right"):
      step = self._dh()
      step(n=20)
      self.assertEqual(step(n=self.FRAMES, **{side: True}), "")
      self.assertEqual(step(), side)
      step = self._dh()
      step(n=self.FRAMES - 2, **{side: True})
      self.assertEqual(step(n=40, **{side: False}), "")       # a tap shorter than that does nothing

  def test_waits_for_the_blind_spot(self):
    step = self._dh()
    self.assertEqual(step(left=True, bsl=True, n=200), "")
    self.assertEqual(step(bsl=False, n=19), "")               # clear for 1 s first
    self.assertEqual(step(bsl=True), "")
    self.assertEqual(step(bsl=False, n=19), "")
    self.assertEqual(step(), "left")
    step = self._dh()
    self.assertEqual(step(left=True, bsr=True, n=11), "left")  # a car on the other side doesn't matter

  def test_one_change_per_blinker(self):
    step = self._dh()
    self.assertEqual(step(left=True, n=11), "left")
    self.assertEqual(step(prob=0.0, n=200), "")               # done, blinker still on
    self.assertEqual(step.state(), "preLaneChange")
    self.assertEqual(step(prob=1.0, pressed=True, torque=1.0), "left")  # a nudge asks for another
    step(prob=0.0, pressed=False, torque=0.0, n=20)
    step(left=False, n=2)
    self.assertEqual(step(prob=1.0, left=True, n=11), "left")  # so does the blinker, again

  def test_needs_a_request_while_steering(self):
    step = self._dh()
    step(left=True, lat=False, n=20)
    self.assertEqual(step(lat=True, n=200), "")               # steering turned on with the blinker already on
    step = self._dh()
    self.assertEqual(step(left=True, lat=False, n=200), "")   # ACC only
    step = self._dh()
    step(left=True, brake=True, n=5)
    self.assertEqual(step(brake=False, n=200), "")
    step = self._dh()
    self.assertEqual(step(left=True, pressed=True, torque=-1.0, n=200), "")  # the driver steers the other way
    self.assertEqual(step(left=True, v=8.0, pressed=False, n=200), "")       # below 20 mph

  def test_without_sensors_it_takes_a_nudge(self):
    from opendbc.car.hyundai.values import HyundaiFlags
    from openpilot.apex.lane_change import has_blindspot_monitor
    self.assertTrue(has_blindspot_monitor(types.SimpleNamespace(brand="hyundai", flags=int(HyundaiFlags.HAS_BSM))))
    self.assertFalse(has_blindspot_monitor(types.SimpleNamespace(brand="hyundai", flags=0)))
    step = self._dh(auto=False)
    self.assertEqual(step(left=True, n=200), "")
    self.assertEqual(step(pressed=True, torque=1.0), "left")

  def test_only_into_a_lane_that_is_there(self):
    from openpilot.apex import lane_change as lc
    self.assertTrue(lc.lane_there(_lane_model(), True))
    self.assertFalse(lc.lane_there(_lane_model(left_edge=1.3, left_prob=0.0), True))    # left lane: edge 1.3 m past our line
    self.assertFalse(lc.lane_there(_lane_model(right_edge=3.0, right_prob=0.02), False))  # just a shoulder
    self.assertTrue(lc.lane_there(_lane_model(right_edge=3.6, right_prob=0.8), False))   # far line seen, room for it
    self.assertTrue(lc.lane_there(_lane_model(left_edge=6.0, left_prob=0.1), True))      # faint line, but a lane's width of road
    self.assertFalse(lc.lane_there(types.SimpleNamespace(laneLines=[], laneLineProbs=[], roadEdges=[]), True))
    step = self._dh()
    self.assertEqual(step(left=True, model=_lane_model(left_edge=1.3, left_prob=0.0), n=200), "")  # no lane: waits
    self.assertEqual(step.state(), "preLaneChange")
    self.assertEqual(step(model=_lane_model(), n=lc.LANE_FRAMES_OK - 1), "")  # a lane shows up: seen long enough first ...
    self.assertEqual(step(n=self.FRAMES - 1), "")                              # ... then the usual 0.5 s
    self.assertEqual(step(), "left")
    step = self._dh()
    self.assertEqual(step(right=True, model=_lane_model(right_edge=2.5, right_prob=0.0), n=200), "")
    self.assertEqual(step(pressed=True, torque=-1.0), "right")  # a nudge still does it: the driver can see
    step = self._dh()
    self.assertEqual(step(left=True, model=None, n=200), "")     # no model, no lanes

  def test_auto_from_45_mph(self):
    with mock.patch.object(apex, "load_config", lambda: dict(apex.DEFAULT_CONFIG)):
      step = self._dh()
      self.assertEqual(step(left=True, v=44.0 * 0.44704, n=200), "")
      self.assertEqual(step(v=46.0 * 0.44704, n=self.FRAMES - 1), "")
      self.assertEqual(step(), "left")
      from openpilot.apex.lateral.blinker_pause import BlinkerPauseLateral
      bp = BlinkerPauseLateral()
      self.assertAlmostEqual(bp.min_speed_ms, 45.0 * 0.44704)  # below it the blinker means a turn

  def test_slowing_down_does_not_drop_steering_halfway(self):
    from openpilot.apex.lateral.blinker_pause import BlinkerPauseLateral
    bp = BlinkerPauseLateral()
    bp.refresh_config = lambda force=False: None
    bp.enabled, bp.min_speed_ms = True, 27.0
    cs = types.SimpleNamespace(leftBlinker=True, rightBlinker=False, vEgo=28.0)
    self.assertFalse(bp.update(cs, lane_changing=True, now=1.0))
    cs.vEgo = 26.0
    self.assertFalse(bp.update(cs, lane_changing=True, now=1.1))
    self.assertTrue(bp.update(cs, lane_changing=False, now=1.2))   # finished
    self.assertTrue(bp.update(cs, lane_changing=True, now=1.3))    # once paused it stays paused


class TestDashIcon(unittest.TestCase):
  def test_green_only_while_steering(self):
    """ACC alone showed the green steering icon (1.0.0-1.0.3): the driver thought the car was steering."""
    from opendbc.can import CANParser
    from opendbc.car import Bus, structs
    from opendbc.car.hyundai.carcontroller import CarController
    from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags
    CP = structs.CarParams.new_message(brand="hyundai", carFingerprint=str(CAR.KIA_K5_2021), flags=int(HyundaiFlags.SEND_LFA | HyundaiFlags.CHECKSUM_CRC8))
    dbc = DBC[CAR.KIA_K5_2021]
    lkas = dict.fromkeys(("CF_Lkas_LdwsActivemode", "CF_Lkas_LdwsSysState", "CF_Lkas_SysWarning", "CF_Lkas_LdwsLHWarning", "CF_Lkas_LdwsRHWarning",
                          "CF_Lkas_HbaLamp", "CF_Lkas_FcwBasReq", "CF_Lkas_HbaSysState", "CF_Lkas_FcwOpt", "CF_Lkas_HbaOpt", "CF_Lkas_FcwSysState",
                          "CF_Lkas_FcwCollisionWarning", "CF_Lkas_FusionState", "CF_Lkas_FcwOpt_USM", "CF_Lkas_LdwsOpt_USM"), 0)
    #       ACC    steering armed  -> car icon (2 green), steering state (3 on), wheel (2 green, 1 white, 0 none)
    for acc, steering, armed, want in ((False, False, False, (1, 4, 0)), (True, False, False, (1, 4, 0)), (True, False, True, (1, 4, 1)),
                                       (False, True, True, (2, 3, 2)), (True, True, True, (2, 3, 2))):
      with self.subTest(acc=acc, steering=steering, armed=armed):
        CC = structs.CarControl.new_message(enabled=acc, latActive=steering)
        CC.hudControl.leftLaneVisible = CC.hudControl.rightLaneVisible = True
        CC.hudControl.lanesVisible = armed
        CS = types.SimpleNamespace(out=types.SimpleNamespace(steeringTorque=0.0, steeringAngleDeg=0.0, brakePressed=False), is_metric=False, lkas11=lkas, clu11={})
        _, msgs = CarController(dbc, CP).update(CC.as_reader(), CS, 0)
        cp = CANParser(dbc[Bus.pt], [("LKAS11", 0), ("LFAHDA_MFC", 0)], 0)
        cp.update([(1, msgs)])
        self.assertEqual((cp.vl["LKAS11"]["CF_Lkas_FcwOpt_USM"], cp.vl["LKAS11"]["CF_Lkas_LdwsSysState"], cp.vl["LFAHDA_MFC"]["LFA_Icon_State"]), want)
        self.assertEqual(cp.vl["LKAS11"]["CF_Lkas_ActToi"], int(steering))


class TestAlertVolume(unittest.TestCase):
  def test_every_sound_is_turned_down(self):
    try:
      from openpilot.selfdrive.ui import soundd
    except ImportError as e:
      self.skipTest(f"needs the comma: {e}")
    s = soundd.Soundd()
    for alert in soundd.sound_list:
      with self.subTest(alert=alert):
        s.current_alert = s.current_sound = alert
        s.current_sound_frame, s.current_volume = 0, 1.0
        n = len(s.loaded_sounds[alert])
        self.assertAlmostEqual(float(np.abs(s.get_sound_data(n)).max()), 0.4 * float(np.abs(s.loaded_sounds[alert]).max()), places=5)


class TestMadsController(unittest.TestCase):
  def test_mads_independent_axes_and_lkas_toggle(self):
    from opendbc.car.structs import car
    from openpilot.apex.mads import MadsController

    GearShifter = car.CarState.GearShifter
    ButtonType = car.CarState.ButtonEvent.Type
    cp = types.SimpleNamespace(passive=False)
    mc = MadsController(cp)
    mc.feature_enabled = True

    def make_cs(*, main=True, gear=GearShifter.drive, door=False, lkas_press=False):
      btns = [types.SimpleNamespace(type=ButtonType.lkas, pressed=True)] if lkas_press else []
      return types.SimpleNamespace(
        cruiseState=types.SimpleNamespace(available=main),
        buttonEvents=btns,
        steerFaultPermanent=False,
        steerFaultTemporary=False,
        canValid=True,
        standstill=False,
        gearShifter=gear,
        doorOpen=door,
        brakeHoldActive=False,
        parkingBrake=False,
      )

    # Neither Main nor engaging ACC turns steering on
    en, act, paused = mc.update(make_cs(main=True), selfdrive_enabled=False, selfdrive_active=False, initialized=True)
    self.assertEqual((en, act, paused), (False, False, False))
    en, act, paused = mc.update(make_cs(main=True), selfdrive_enabled=True, selfdrive_active=True, initialized=True)
    self.assertEqual((en, act, paused), (False, False, False))

    # LKAS button turns it on, also with ACC off
    en, act, paused = mc.update(make_cs(main=True, lkas_press=True), selfdrive_enabled=False, selfdrive_active=False, initialized=True)
    self.assertEqual((en, act, paused), (True, True, False))

    # Reverse gear -> silently pauses, auto-resumes back in Drive
    en, act, paused = mc.update(make_cs(main=True, gear=GearShifter.reverse), False, False, True)
    self.assertEqual((en, act, paused), (True, False, True))
    en, act, paused = mc.update(make_cs(main=True, gear=GearShifter.drive), False, False, True)
    self.assertEqual((en, act, paused), (True, True, False))

    # LKAS button toggles lateral OFF while Main & ACC remain ON (longitudinal-only!)
    en, act, paused = mc.update(make_cs(main=True, lkas_press=True), selfdrive_enabled=True, selfdrive_active=True, initialized=True)
    self.assertEqual((en, act, paused), (False, False, False))

    # LKAS button toggles lateral back ON
    en, act, paused = mc.update(make_cs(main=True, lkas_press=True), selfdrive_enabled=True, selfdrive_active=True, initialized=True)
    self.assertEqual((en, act, paused), (True, True, False))

    # Main turns OFF -> disarms lateral
    en, act, paused = mc.update(make_cs(main=False), False, False, True)
    self.assertEqual((en, act, paused), (False, False, False))

  def _mads(self, op_long=False, main=True):
    """A controller and a step(), from a car that's on with Cruise Main as given."""
    from opendbc.car.structs import car
    from openpilot.apex.mads import MadsController
    Gear, Btn = car.CarState.GearShifter, car.CarState.ButtonEvent.Type
    mc = MadsController(types.SimpleNamespace(passive=False, openpilotLongitudinalControl=op_long))
    mc.feature_enabled = True
    last = []
    state = dict(main=main, long=False, eps_temp=False, gear="drive", door=False, still=False)

    def step(press=None, n=1, initialized=True, hard=False, soft=False, no_entry=False, repeat=False, **changes):
      state.update(changes)
      for i in range(n):
        btns = [types.SimpleNamespace(type=getattr(Btn, press), pressed=True)] if press and i == 0 else []
        cs = types.SimpleNamespace(
          cruiseState=types.SimpleNamespace(available=state["main"]), buttonEvents=btns,
          steerFaultPermanent=False, steerFaultTemporary=state["eps_temp"], canValid=True, gearShifter=getattr(Gear, state["gear"]), standstill=state["still"],
          doorOpen=state["door"], brakeHoldActive=False, parkingBrake=False)
        last[:] = last if repeat else [cs]
        out = mc.update(last[0], state["long"], state["long"], initialized, hard_blocked=hard, soft_blocked=soft, no_entry=no_entry)
        if press and i == 0:
          step.refused = mc.refused
      return out[1]
    return step

  def test_mads_lfa_press_always_toggles(self):
    for op_long in (False, True):
      with self.subTest(op_long=op_long):
        step = self._mads(op_long, main=op_long)  # stock SCC: Main off. OP long: Main isn't on CAN, reads on
        self.assertFalse(step())
        self.assertTrue(step("lkas"))
        self.assertTrue(step(n=500))
        self.assertFalse(step("lkas"))
        self.assertFalse(step(n=500))
        self.assertTrue(step("lkas"))

  def test_mads_steering_and_acc_are_independent(self):
    with mock.patch.object(apex, "load_config", return_value={"mads_enabled": True, "mads_main_enables_lat": True}), \
         mock.patch("openpilot.apex.mads.load_config", return_value={"mads_enabled": True, "mads_main_enables_lat": True}):
      for op_long in (False, True):
        with self.subTest(op_long=op_long):               # the old config key is still on the device, and means nothing
          step = self._mads(op_long, main=False)
          self.assertFalse(step(main=True, n=10))
          self.assertFalse(step("mainCruise", n=10))
          self.assertFalse(step(long=True, n=500))        # ACC alone
          self.assertTrue(step("lkas", n=10))             # both
          self.assertTrue(step(long=False, n=500))        # steering alone
          self.assertTrue(step(long=True, n=10))
          self.assertFalse(step("lkas", n=10))            # ACC alone again
          self.assertFalse(step(long=False, n=10))
          self.assertFalse(step(long=True, n=10))
          self.assertTrue(step("lkas"))
          self.assertFalse(step(main=False, long=False))  # the panda drops its latch with Main too
          self.assertFalse(step(main=True, n=10))

  def test_mads_park(self):
    step = self._mads()
    self.assertFalse(step("lkas", gear="park", n=10))     # nothing happens, and nothing to say about it
    self.assertFalse(step.refused)
    self.assertFalse(step(gear="drive", n=10))
    self.assertTrue(step("lkas"))
    self.assertFalse(step(gear="reverse", n=10))          # a pause
    self.assertFalse(step(gear="neutral", n=10))
    self.assertTrue(step(gear="drive"))
    self.assertFalse(step(gear="park", n=10))             # off
    self.assertFalse(step(gear="drive", n=10))
    self.assertTrue(step("lkas"))

  def test_parked_is_published_for_the_web_ui(self):
    from openpilot.apex import mads
    from openpilot.apex.web import webserver as ws
    with tempfile.TemporaryDirectory() as td, mock.patch.object(mads, "MADS_SHM_PATH", Path(td) / "mads"), \
         mock.patch.object(ws, "_is_offroad", return_value=False):
      self.assertFalse(ws._safe_to_stop())                  # nothing running that could tell
      step = self._mads()
      for gear, still, acc, parked in (("drive", True, False, False), ("park", False, False, False), ("park", True, False, True),
                                       ("park", True, True, False), ("neutral", True, False, False), ("park", True, False, True)):
        step(gear=gear, still=still, long=acc)
        self.assertEqual(ws._safe_to_stop(), parked, (gear, still, acc))
      step(initialized=False)                               # still starting up
      self.assertTrue(ws._safe_to_stop())
      step(repeat=True)                                     # card died, this is the last it said
      self.assertFalse(ws._safe_to_stop())
      step()
      self.assertTrue(ws._safe_to_stop())
      with mock.patch.object(mads.time, "monotonic", return_value=time.monotonic() + 1.0):
        self.assertFalse(ws._safe_to_stop())                # selfdrived stopped saying so

  def test_mads_refused_press_is_reported(self):
    step = self._mads(main=False)
    self.assertFalse(step("lkas", no_entry=True))
    self.assertTrue(step.refused)
    self.assertFalse(step("lkas", initialized=False))
    self.assertTrue(step.refused)
    self.assertTrue(step("lkas"))
    self.assertFalse(step.refused)

  def test_mads_soft_fault_grace(self):
    step = self._mads()
    self.assertTrue(step("lkas"))
    self.assertTrue(step(soft=True, no_entry=True, n=20))     # a blip never costs the driver steering
    self.assertTrue(step())
    self.assertTrue(step(soft=True, no_entry=True, n=299))
    self.assertFalse(step(soft=True, no_entry=True))          # 3 s of it does
    self.assertFalse(step(n=500))                             # and it stays off until a press
    self.assertTrue(step("lkas"))

  def test_mads_soft_fault_after_acc_timed_out(self):
    step = self._mads()
    self.assertTrue(step("lkas", long=True, n=10))
    self.assertFalse(step(long=False, soft=True, no_entry=True))

  def test_mads_hard_fault_needs_a_press(self):
    step = self._mads()
    self.assertTrue(step("lkas"))
    self.assertFalse(step(hard=True, no_entry=True))
    self.assertFalse(step(n=500))
    self.assertFalse(step(long=True, n=5))
    self.assertTrue(step("lkas"))

  def test_mads_driver_eps_cutout_resumes(self):
    step = self._mads()
    self.assertTrue(step("lkas"))
    self.assertFalse(step(eps_temp=True, n=100))
    self.assertTrue(step(eps_temp=False))

  def test_lateral_only_alerts(self):
    """Parked or paused steering never shows a take-over alert, a real fault still does."""
    try:
      from openpilot.selfdrive.selfdrived import selfdrived as sd
    except ImportError as e:
      self.skipTest(f"needs the comma: {e}")
    from opendbc.car.structs import car
    from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
    from openpilot.selfdrive.selfdrived.events import Events
    from openpilot.selfdrive.selfdrived.state import StateMachine

    def alert(gear, *events, refused=False):
      d = object.__new__(sd.SelfdriveD)
      d.CP, d.sm, d.is_metric = car.CarParams.new_message(), types.SimpleNamespace(frame=1), False
      d.state_machine, d.AM, d.events, d.enabled = StateMachine(), AlertManager(), Events(), False
      d.personality = next(iter(sd.LONGITUDINAL_PERSONALITY_MAP))
      d.mads = types.SimpleNamespace(enabled=not refused, refused=refused, soft_timer=0)
      for e in events:
        d.events.add(getattr(sd.EventName, e))
      d.update_alerts(car.CarState.new_message(gearShifter=gear))
      return d.AM.current_alert.alert_type

    self.assertEqual(alert("park", "wrongGear", "doorOpen"), "")
    self.assertEqual(alert("park", "wrongGear", refused=True), "")
    self.assertEqual(alert("neutral", "wrongGear"), "")
    self.assertEqual(alert("drive", "doorOpen"), "")
    self.assertEqual(alert("drive", "commIssue", "doorOpen"), "commIssue/softDisable")
    self.assertEqual(alert("park", "controlsMismatch", "wrongGear"), "controlsMismatch/immediateDisable")
    self.assertEqual(alert("drive", "sensorDataInvalid", "wrongCarMode", refused=True), "sensorDataInvalid/noEntry")

  def test_dm_stub_valid_capnp_schema(self):
    from openpilot.cereal import log
    dat = log.Event.new_message()
    state = dat.init("driverMonitoringState")
    state.alertLevel = log.DriverMonitoringState.AlertLevel.none
    state.lockout = False
    state.alwaysOnLockout = False
    state.alwaysOn = False
    state.visionPolicyState.alwaysOnSleep.warning = False
    state.visionPolicyState.uncertainOffroadAlertPercent = 0
    self.assertFalse(state.lockout)
    self.assertEqual(state.visionPolicyState.uncertainOffroadAlertPercent, 0)


class TestDeviceRegressions(unittest.TestCase):
  def test_drive_recorded_before_the_clock_was_set_is_kept(self):
    from openpilot.apex.web import drive_retention as dr
    with tempfile.TemporaryDirectory() as td:
      now = dr.CLOCK_FLOOR + 60 * 86400
      for name, mtime in (("00000001--a--0", 1760000000), ("00000002--b--0", now - 30 * 86400), ("00000003--c--0", now - 60)):
        os.mkdir(Path(td) / name)
        os.utime(Path(td) / name, (mtime, mtime))
      self.assertEqual(dr.expired_routes(td, os.listdir(td), now), {"00000002--b"})

  def test_map_download_survives_a_reboot(self):
    try:
      from openpilot.apex.sla import mapd_manager as mm
    except ImportError:
      self.skipTest("needs the built msgq (runs on the comma)")
    with tempfile.TemporaryDirectory() as td:
      d = Path(td)
      with mock.patch.multiple(mm, CONFIG_DIR=d, MEM_PARAMS_DIR=d / "mem", OSM_UPDATE_FLAG=d / "flag", OSM_DOWNLOADED_TS=d / "ts",
                               OSM_IN_PROGRESS=d / "busy", OSM_TILES=d / "offline", _asked_at=0.0, _asks=0):
        mm.request_osm_download("US")
        mm._process_pending_download()
        self.assertIn("US", mm._read_mem("OSMDownloadLocations"))
        mm._write_mem("OSMDownloadLocations", "")     # an idle mapd wrote over it before reading: asked again
        mm._process_pending_download()
        self.assertIn("US", mm._read_mem("OSMDownloadLocations"))
        self.assertFalse((d / "ts").exists())
        mm._write_mem("OSMDownloadLocations", "")     # reboot halfway
        mm.resume_interrupted_download()
        mm._process_pending_download()
        self.assertIn("US", mm._read_mem("OSMDownloadLocations"))
        (d / "offline").mkdir()
        mm._write_mem("OSMDownloadLocations", "")
        mm._asked_at -= 600
        mm._process_pending_download()
        self.assertTrue((d / "ts").exists())
        self.assertFalse((d / "busy").exists())

  def test_web_version_runs_git_once_while_driving(self):
    from openpilot.apex.web import webserver as ws
    with mock.patch.object(ws, "_version_cache", None), mock.patch.object(ws, "_is_offroad", return_value=False), \
         mock.patch.object(ws, "_run_git", return_value=(0, "x")) as git:
      first = ws._version_info()
      calls = git.call_count
      self.assertEqual(ws._version_info(), first)
      self.assertEqual(git.call_count, calls)

  def test_flash_in_park_with_the_engine_on(self):
    from openpilot.apex.web import webserver as ws
    def git(args, timeout=0):
      ran.append(args[0])
      return 0, "prebuilt"
    for parked, code, steps, reboots in (([True, True, True], 200, ["remote", "fetch", "ls-tree", "checkout", "reset"], 1),
                                         ([False], 409, [], 0),
                                         ([True, False], 409, ["remote", "fetch", "ls-tree"], 0),
                                         ([True, True, False], 409, ["remote", "fetch", "ls-tree", "checkout", "reset"], 0)):
      ran = []
      with self.subTest(parked=parked), mock.patch.object(ws, "_is_offroad", return_value=False), mock.patch.object(ws, "_run_git", git), \
           mock.patch.object(ws, "_is_parked", side_effect=parked), mock.patch.object(ws.subprocess, "Popen") as popen, \
           mock.patch.object(ws.shutil, "rmtree"):
        self.assertEqual(ws._flash_branch("1.0.6")[0], code)
        self.assertEqual((ran, popen.call_count), (steps, reboots))

  def test_branches_newest_version_first(self):
    from openpilot.apex.web import webserver as ws
    names = ["1.0.2", "dev", "1.0.10", "main", "1.1.0", "1.0.9"]
    self.assertEqual(sorted(names, key=ws._version_key), ["main", "1.1.0", "1.0.10", "1.0.9", "1.0.2", "dev"])

  def test_rejected_small_model_goes_back_to_builtin(self):
    from openpilot.apex import models_ui
    with tempfile.TemporaryDirectory() as td:
      d = Path(td)
      (d / "old.pkl").write_bytes(b"x")
      with mock.patch.object(apex, "CONFIG_DIR", d), mock.patch.object(apex, "CONFIG_PATH", d / "config.json"), \
           mock.patch.object(models_ui, "SMALL_MODELS_DIR", d):
        self.assertTrue(models_ui.select_small_model("old")["ok"])
        self.assertEqual(models_ui.resolve_small_model_path(Path("builtin")), d / "old.pkl")
        models_ui.reject_small_model("ValueError: no")
        self.assertEqual(models_ui.resolve_small_model_path(Path("builtin")), Path("builtin"))
        self.assertIn("old", models_ui.small_model_error())


class TestSpeedLimitAssist(unittest.TestCase):
  def test_preactive_confirm_ratio_carry_and_ramp(self):
    from openpilot.apex.sla.shm import MapSpeedSnapshot
    from openpilot.apex.sla.speed_limit_assist import SpeedLimitAssist
    from opendbc.car.structs import car

    ButtonType = car.CarState.ButtonEvent.Type
    sla = SpeedLimitAssist(is_metric=False)
    sla.enabled = True
    limit_45 = 45.0 * 0.44704
    limit_30 = 30.0 * 0.44704
    now = time.monotonic()
    snap_45 = MapSpeedSnapshot(valid=True, speed_limit=limit_45, next_speed_limit=0.0, next_distance=0.0, ts=now)

    # Engage at 50 mph in a 45 mph zone -> wait 0.5s guard -> enters preActive
    for _ in range(15):
      sla.update(long_enabled=True, v_ego=22.0, a_ego=0.0, v_cruise_kph=50.0 * 1.60934, is_metric=False, map_snap=snap_45, publish=False)
    self.assertEqual(sla.state, "preActive")

    # Tap decelCruise (down arrow since 50 > 45) -> activates and adopts 50 mph (+11.1%)
    btn_rel = types.SimpleNamespace(type=ButtonType.decelCruise, pressed=False)
    sla.observe_buttons([btn_rel])
    sla.update(long_enabled=True, v_ego=22.0, a_ego=0.0, v_cruise_kph=50.0 * 1.60934, is_metric=False, map_snap=snap_45, publish=False)
    self.assertIn(sla.state, ("active", "adapting"))
    self.assertAlmostEqual(sla._ratio, (50.0 - 45.0) / 45.0, delta=0.02)

    # Approaching a 30 mph zone 120 m ahead -> after confirmation (3 frames) + ~0.8 s descent,
    # predictive ramp walks set speed down past GATE_V_MARGIN (0.5 m/s) & activates gas gate
    snap_approach = MapSpeedSnapshot(valid=True, speed_limit=limit_45, next_speed_limit=limit_30, next_distance=120.0, ts=time.monotonic())
    for _ in range(30):
      sla.update(long_enabled=True, v_ego=22.0, a_ego=0.0, v_cruise_kph=50.0 * 1.60934, is_metric=False, map_snap=snap_approach, publish=False)
    self.assertLess(sla.v_cruise_target, 50.0 * 0.44704 - 0.6)
    self.assertTrue(sla.gas_gate_active)

  def _sla_drive(self, sla, limit_mph, set_mph, frames, buttons=(), v_mph=None):
    from openpilot.apex.sla.shm import MapSpeedSnapshot
    snap = MapSpeedSnapshot(valid=True, speed_limit=limit_mph * 0.44704, next_speed_limit=0.0, next_distance=0.0, ts=time.monotonic())
    v = (v_mph if v_mph is not None else set_mph) * 0.44704
    for i in range(frames):
      if i == 0 and buttons:
        sla.observe_buttons(list(buttons))
      sla.update(long_enabled=True, v_ego=v, a_ego=0.0, v_cruise_kph=set_mph * 1.609344, is_metric=False, map_snap=snap, publish=False)

  def test_new_zone_asks_in_the_limits_direction_and_carries_the_offset(self):
    from opendbc.car.structs import car
    from openpilot.apex.sla.speed_limit_assist import SpeedLimitAssist
    up = types.SimpleNamespace(type=car.CarState.ButtonEvent.Type.accelCruise, pressed=False)
    sla = SpeedLimitAssist(is_metric=False)
    sla.enabled = True
    self._sla_drive(sla, 45, 60, 80)          # declined: let the 2 s ask run out
    self.assertEqual(sla.state, "inactive")
    self._sla_drive(sla, 55, 60, 1)           # 45 -> 55 zone, set speed 60 is above the new limit
    self.assertEqual((sla.state, sla._ask_dir), ("preActive", 1))   # still asks UP: the limit went up
    self._sla_drive(sla, 55, 60, 1, buttons=[up])
    self.assertIn(sla.state, ("active", "adapting"))
    self.assertAlmostEqual(sla._ratio, (60 - 45) / 45, places=3)  # 60 in a 45 carried into the 55
    goal = 55 * (1 + (60 - 45) / 45) * 0.44704
    self.assertLess(sla.v_cruise_target, 61.0 * 0.44704)          # no jump: starts from 60
    self._sla_drive(sla, 55, 60, 20)
    self.assertLess(sla.v_cruise_target, goal - 0.5)               # 1 s later still on the way
    self._sla_drive(sla, 55, 60, 400)
    self.assertAlmostEqual(sla.v_cruise_target, goal, delta=0.05)

  def test_first_ask_points_from_set_speed_to_the_limit(self):
    from openpilot.apex.sla.speed_limit_assist import SpeedLimitAssist
    sla = SpeedLimitAssist(is_metric=False)
    sla.enabled = True
    self._sla_drive(sla, 45, 50, 15)
    self.assertEqual((sla.state, sla._ask_dir), ("preActive", -1))  # 50 in a 45: down

  def test_zone_change_while_on_walks_instead_of_braking(self):
    from opendbc.car.structs import car
    from openpilot.apex.sla.speed_limit_assist import SpeedLimitAssist
    down = types.SimpleNamespace(type=car.CarState.ButtonEvent.Type.decelCruise, pressed=False)
    sla = SpeedLimitAssist(is_metric=False)
    sla.enabled = True
    self._sla_drive(sla, 45, 50, 15)
    self._sla_drive(sla, 45, 50, 5, buttons=[down])
    self.assertIn(sla.state, ("active", "adapting"))
    before = sla.v_cruise_target
    self._sla_drive(sla, 35, 50, 1)           # unannounced drop to 35
    self.assertIn(sla.state, ("active", "adapting"))                # stays on
    self.assertGreater(sla.v_cruise_target, before - 0.05)          # no sudden drop
    self._sla_drive(sla, 35, 50, 20)
    self.assertLess(sla.v_cruise_target, before - 0.2)
    self.assertGreater(sla.v_cruise_target, before - 0.8 * 1.0 - 0.05)  # at most 0.8 m/s^2

  def test_driver_set_speed_wins_while_sla_walks_it_down(self):
    """1.1.9, route 0000002b: SLA walked 40 -> 30 at ~39 mph, each + press came back down 0.6 s later."""
    from opendbc.car.structs import car
    from openpilot.apex.sla.speed_limit_assist import SpeedLimitAssist
    Type = car.CarState.ButtonEvent.Type
    sla = SpeedLimitAssist(is_metric=False)
    sla.enabled = True
    self._sla_drive(sla, 40, 40, 15)                      # 40 in a 40: matches, SLA on at 0%
    self.assertIn(sla.state, ("active", "adapting"))
    self._sla_drive(sla, 30, 40, 40, v_mph=39)            # the limit drops to 30: SLA walks the set speed down
    self.assertLess(sla.v_cruise_target, 38 * 0.44704)
    set_mph = round(sla.v_cruise_target / 0.44704) + 1    # the driver presses + once
    self._sla_drive(sla, 30, set_mph, 1, v_mph=39, buttons=[types.SimpleNamespace(type=Type.accelCruise, pressed=True),
                                                            types.SimpleNamespace(type=Type.accelCruise, pressed=False)])
    self._sla_drive(sla, 30, set_mph, 200, v_mph=39)      # 10 s later
    self.assertEqual(sla.state, "inactive")               # SLA let go: the set speed is the driver's
    self.assertGreaterEqual(sla.update(long_enabled=True, v_ego=39 * 0.44704, a_ego=0.0, v_cruise_kph=set_mph * 1.609344,
                                       is_metric=False, publish=False), 255.0)   # no target: card keeps the driver's speed
    self._sla_drive(sla, 25, set_mph, 1, v_mph=39)        # the next zone asks again
    self.assertEqual((sla.state, sla._ask_dir), ("preActive", -1))

  def test_bridge_keeps_the_drivers_speed_once_sla_lets_go(self):
    from opendbc.car.structs import car
    from openpilot.apex.sla import shm as sla_shm
    from openpilot.apex.sla.speed_limit_assist import SlaCruiseBridge
    Type = car.CarState.ButtonEvent.Type
    with tempfile.TemporaryDirectory() as td:
      with mock.patch.object(sla_shm, "SLA_BTN_SHM_PATH", Path(td) / "btn"), mock.patch.object(sla_shm, "SLA_SHM_PATH", Path(td) / "sla"):
        bridge = SlaCruiseBridge()
        sla_shm.write_sla_state(state="active", v_cruise_target=14.0, gas_gate=False, speed_limit=13.4, next_limit=0.0,
                                next_distance=0.0, ratio=0.0, req_plus=False, req_minus=False)
        bridge._prev_state = "active"
        cs = types.SimpleNamespace(buttonEvents=[types.SimpleNamespace(type=Type.accelCruise, pressed=False)])
        bridge.update_v_cruise(cs, True, False, 56.3)
        sla_shm.write_sla_state(state="inactive", v_cruise_target=0.0, gas_gate=False, speed_limit=13.4, next_limit=0.0,
                                next_distance=0.0, ratio=0.0, req_plus=False, req_minus=False)
        empty = types.SimpleNamespace(buttonEvents=[])
        v = 56.3
        for _ in range(200):
          v = bridge.update_v_cruise(empty, True, False, v)
        self.assertEqual(v, 56.3)

  def test_preactive_window_is_two_seconds(self):
    from openpilot.apex.sla.shm import MapSpeedSnapshot
    from openpilot.apex.sla.speed_limit_assist import SpeedLimitAssist
    sla = SpeedLimitAssist(is_metric=False)
    sla.enabled = True
    snap = MapSpeedSnapshot(valid=True, speed_limit=45.0 * 0.44704, next_speed_limit=0.0, next_distance=0.0, ts=time.monotonic())
    states = []
    for _ in range(60):  # 3 s at 20 Hz
      sla.update(long_enabled=True, v_ego=22.0, a_ego=0.0, v_cruise_kph=50.0 * 1.60934, is_metric=False, map_snap=snap, publish=False)
      states.append(sla.state)
    first = states.index("preActive")
    self.assertEqual(states.count("preActive"), 40)
    self.assertEqual(states[first + 40], "inactive")

  def test_sla_button_ring_no_lost_taps_and_long_press(self):
    from opendbc.car.structs import car
    from openpilot.apex.sla import shm as sla_shm
    from openpilot.apex.sla.speed_limit_assist import SlaCruiseBridge, SpeedLimitAssist

    ButtonType = car.CarState.ButtonEvent.Type
    with tempfile.TemporaryDirectory() as td:
      btn_path = Path(td) / "apex_sla_btn"
      sla_path = Path(td) / "apex_sla"
      with mock.patch.object(sla_shm, "SLA_BTN_SHM_PATH", btn_path), \
           mock.patch.object(sla_shm, "SLA_SHM_PATH", sla_path):
        sla_shm._btn_ring_seq = 0
        sla_shm._btn_ring_buf.clear()
        bridge = SlaCruiseBridge()
        sla = SpeedLimitAssist()
        # Simulate 5 rapid 100 Hz button press+release pairs between two 20 Hz plannerd ticks
        for _ in range(5):
          cs_p = types.SimpleNamespace(buttonEvents=[types.SimpleNamespace(type=ButtonType.accelCruise, pressed=True)])
          cs_r = types.SimpleNamespace(buttonEvents=[types.SimpleNamespace(type=ButtonType.accelCruise, pressed=False)])
          bridge.update_v_cruise(cs_p, True, False, 80.0)
          bridge.update_v_cruise(cs_r, True, False, 80.0)
        seq, evs = sla_shm.drain_sla_buttons(0)
        self.assertEqual(len(evs), 10)  # zero lost events!

        # Long press held for 120 frames (1.2 s) must NOT let SLA overwrite v_cruise_kph
        sla_shm.write_sla_state(
          state="active", v_cruise_target=20.0, gas_gate=False,
          speed_limit=20.0, next_limit=0.0, next_distance=0.0, ratio=0.0, req_plus=False, req_minus=False,
        )
        bridge._prev_state = "active"
        cs_hold_start = types.SimpleNamespace(buttonEvents=[types.SimpleNamespace(type=ButtonType.accelCruise, pressed=True)])
        cs_empty = types.SimpleNamespace(buttonEvents=[])
        v = bridge.update_v_cruise(cs_hold_start, True, False, 90.0)
        for _ in range(120):
          v = bridge.update_v_cruise(cs_empty, True, False, 90.0)
        self.assertEqual(v, 90.0)  # never snapped back during 1.2s hold!


class TestOffroadPower(unittest.TestCase):
  """1.1.7: with the car off the comma stays up 16 h (Wi-Fi, Web UI, uploads), unless the car battery runs low."""

  def _power_monitoring(self):
    params = types.SimpleNamespace(get=lambda *a, **k: None, get_bool=lambda *a, **k: False, put=lambda *a, **k: None)
    stubs = {
      "openpilot.common.params": types.SimpleNamespace(Params=lambda: params),
      "openpilot.common.hardware": types.SimpleNamespace(HARDWARE=types.SimpleNamespace(get_current_power_draw=lambda: 6.0)),
      "openpilot.common.swaglog": types.SimpleNamespace(cloudlog=types.SimpleNamespace(exception=print)),
    }
    with mock.patch.dict(sys.modules, stubs):
      sys.modules.pop("openpilot.system.hardware.power_monitoring", None)
      import openpilot.system.hardware.power_monitoring as pmod
      sys.modules.pop("openpilot.system.hardware.power_monitoring", None)
    return pmod

  def test_stays_up_16_hours_with_the_car_off(self):
    pmod = self._power_monitoring()
    self.assertEqual(pmod.MAX_TIME_OFFROAD_S, 16 * 3600)
    pm = pmod.PowerMonitoring()
    pm.car_battery_capacity_uWh = 0  # stock powered down here: the charge estimate ran out after a short drive
    with mock.patch.object(pmod.time, "monotonic", return_value=1000.0 + 15.9 * 3600):
      self.assertFalse(pm.should_shutdown(False, True, 1000.0, True))
    with mock.patch.object(pmod.time, "monotonic", return_value=1000.0 + 16.1 * 3600):
      self.assertTrue(pm.should_shutdown(False, True, 1000.0, True))

  def test_low_car_battery_still_powers_down(self):
    pmod = self._power_monitoring()
    pm = pmod.PowerMonitoring()
    pm.car_voltage_mV = 11.5e3
    with mock.patch.object(pmod.time, "monotonic", return_value=1000.0 + 600):
      self.assertTrue(pm.should_shutdown(False, True, 1000.0, True))
      self.assertFalse(pm.should_shutdown(True, True, 1000.0, True))  # never with the ignition on


class TestBraking(unittest.TestCase):
  def test_k5_plans_further_ahead(self):
    k5 = types.SimpleNamespace(carFingerprint="KIA_K5_2021", longitudinalActuatorDelay=0.5)
    other = types.SimpleNamespace(carFingerprint="HYUNDAI_SONATA", longitudinalActuatorDelay=0.5)
    self.assertEqual(apex.long_lookahead(k5), 0.8)
    self.assertEqual(apex.long_lookahead(other), 0.5)

  def test_brakes_ease_off_instead_of_dropping(self):
    br = apex.BrakeRelease(0.01)
    self.assertEqual(br.update(-2.0, True, 20.0, False), -2.0)
    out = [br.update(1.0, True, 20.0, False) for _ in range(150)]
    self.assertAlmostEqual(out[49], -2.0 + 0.75, places=6)   # 0.5 s later: 1.5 m/s^3
    self.assertTrue(all(b >= a for a, b in zip(out, out[1:], strict=False)))
    self.assertEqual(out[-1], 1.0)                            # back to what was asked once out of the brakes

  def test_brake_release_never_adds_braking_or_touches_stops(self):
    br = apex.BrakeRelease(0.01)
    br.update(-2.0, True, 20.0, False)
    self.assertEqual(br.update(-3.0, True, 20.0, False), -3.0)  # more braking passes straight through
    self.assertEqual(br.update(0.5, True, 2.0, False), 0.5)     # slow: stops and launches are left alone
    br.update(-2.0, True, 20.0, False)
    self.assertEqual(br.update(0.5, True, 20.0, True), 0.5)     # pedal
    br.update(-2.0, True, 20.0, False)
    self.assertEqual(br.update(0.5, False, 20.0, False), 0.5)   # not engaged

  def test_brake_assist_lets_go_gently(self):
    self.assertLessEqual(apex.BRAKE_ASSIST_MAX, 0.6)
    self.assertLessEqual(apex.BRAKE_ASSIST_RELEASE, 1.5)

  def _maxed_assist(self):
    ba = apex.BrakeAssist(0.01)
    for _ in range(300):
      ba.update(-2.0, a_ego=-1.0, v_ego=20.0, active=True, pedal=False, stopping=False)
    self.assertAlmostEqual(ba.boost, -apex.BRAKE_ASSIST_MAX, places=3)
    return ba

  def test_brake_assist_never_grows_while_the_plan_eases(self):
    # 12/19 drive, 248-250 s: the lead pulled away and the plan eased, but the car was still slow to let
    # go, so the boost grew back to the max and held -1.3 against a plan at -0.6
    ba = self._maxed_assist()
    target, boosts = -2.0, []
    for _ in range(120):
      target += 1.0 * 0.01  # easing at 1 m/s^3
      out = ba.update(target, a_ego=-1.0, v_ego=20.0, active=True, pedal=False, stopping=False)
      boosts.append(ba.boost)
      self.assertLessEqual(out, target)
    self.assertTrue(all(b >= a for a, b in zip(boosts, boosts[1:], strict=False)))
    self.assertGreater(boosts[-1], -apex.BRAKE_ASSIST_MAX + 0.5)

  def test_brake_assist_lets_go_once_the_car_brakes_harder_than_asked(self):
    ba = self._maxed_assist()
    for _ in range(20):  # same request, the car now at -2.5 against -2.0 asked
      ba.update(-2.0, a_ego=-2.5, v_ego=20.0, active=True, pedal=False, stopping=False)
    self.assertAlmostEqual(ba.boost, -apex.BRAKE_ASSIST_MAX + 0.2 * apex.BRAKE_ASSIST_RELEASE, places=3)
    # braking just as hard as asked: holds what it has, adds nothing
    ba = self._maxed_assist()
    for _ in range(50):
      ba.update(-2.0, a_ego=-2.05, v_ego=20.0, active=True, pedal=False, stopping=False)
    self.assertAlmostEqual(ba.boost, -apex.BRAKE_ASSIST_MAX, places=3)

  def test_brake_assist_never_brakes_less_than_asked(self):
    import random
    rnd = random.Random(7)
    ba = apex.BrakeAssist(0.01)
    target, a_ego = 0.0, 0.0
    for _ in range(5000):
      target = max(-3.5, min(1.5, target + rnd.uniform(-0.05, 0.05)))
      a_ego += (target - a_ego) * 0.02 + rnd.uniform(-0.05, 0.05)
      out = ba.update(target, a_ego, 15.0, True, False, False)
      self.assertLessEqual(out, target + 1e-9)
      self.assertGreaterEqual(out, max(-3.5, target - apex.BRAKE_ASSIST_MAX) - 1e-9)


class TestDownhillCoast(unittest.TestCase):
  """1.1.10: downhill, with no lead to close on, cruise rolls up to 10% over the set speed instead of braking."""

  DT = 0.05

  def setUp(self):
    from openpilot.apex import downhill_coast as dc
    self.dc = dc
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.cfg = dict(apex.DEFAULT_CONFIG)
    p = mock.patch.object(apex, "load_config", side_effect=lambda: dict(self.cfg))
    p.start()
    self.addCleanup(p.stop)
    self.t = 0.0

  def _clock(self):
    return self.t

  def _bias(self, offset_deg=1.5, learned=True):
    b = self.dc.PitchBias(path=Path(self.tmp.name) / "bias.json", clock=self._clock)
    if learned:
      for i in range(30):
        g = math.radians(-1.0 if i % 2 else 1.0)
        b.update(g + math.radians(offset_deg), float(i), [25.0, 0.0, -25.0 * math.tan(g)], True, 0.3, 0.0)
    return b

  def _coast(self, **kw):
    return self.dc.DownhillCoast(self.DT, bias=kw.pop("bias", None) or self._bias(), clock=self._clock)

  def _step(self, c, v, grade_deg, v_set=25.0, offset_deg=1.5, **kw):
    self.t += self.DT
    args = dict(long_enabled=True, v_ego=v, a_ego=0.0, v_set=v_set, v_plan=v,
                pitch=math.radians(grade_deg + offset_deg), gps=None)
    args.update(kw)
    return c.update(**args)

  def test_k5_rolls_faster_only_on_a_real_hill(self):
    self.assertLess(self.dc.natural_accel(25.0, 0.0), -0.3)                  # flat: it slows by itself
    self.assertLess(self.dc.natural_accel(25.0, math.radians(-1.5)), 0.0)    # gentle: still slows, nothing to brake
    self.assertGreater(self.dc.natural_accel(25.0, math.radians(-4.0)), 0.25)

  def test_learns_the_pitch_offset_from_gps(self):
    b = self._bias(offset_deg=1.5)
    self.assertTrue(b.ready)
    self.assertAlmostEqual(math.degrees(b.bias), 1.5, places=2)
    b2 = self.dc.PitchBias(path=Path(self.tmp.name) / "none.json", clock=self._clock)
    self.assertFalse(b2.ready)
    b2.update(0.03, 1.0, [3.0, 0.0, 0.0], True, 0.3, 0.0)   # too slow for a GPS grade
    b2.update(0.03, 2.0, [25.0, 0.0, 0.0], False, 0.3, 0.0)  # no fix
    b2.update(0.03, 3.0, [25.0, 0.0, 0.0], True, 5.0, 0.0)   # bad speed accuracy
    self.assertEqual(b2.samples, 0)

  def test_offset_kept_for_the_next_drive(self):
    path = Path(self.tmp.name) / "bias.json"
    b = self.dc.PitchBias(path=path, clock=self._clock)
    for i in range(30):
      b.update(math.radians(1.4), float(i), [25.0, 0.0, 0.0], True, 0.3, 0.0)
    self.t = self.dc.BIAS_SAVE_S + 1.0
    b.update(math.radians(1.4), 99.0, [25.0, 0.0, 0.0], True, 0.3, 0.0)
    b2 = self.dc.PitchBias(path=path, clock=self._clock)
    self.assertTrue(b2.ready)
    self.assertAlmostEqual(math.degrees(b2.bias), 1.4, places=2)

  def test_no_grade_means_stock(self):
    c = self._coast(bias=self._bias(learned=False))
    for _ in range(40):
      self.assertIsNone(self._step(c, 25.2, -5.0))

  def test_flat_road_is_stock(self):
    c = self._coast()
    for _ in range(40):
      self.assertIsNone(self._step(c, 25.5, 0.0))

  def test_rolls_down_a_hill_to_the_cap_without_braking(self):
    c = self._coast()
    v, cap, outs = 25.0, 25.0 * 1.10, []
    for _ in range(int(120 / self.DT)):  # 2 min of -5 deg
      a = self._step(c, v, -5.0)
      self.assertIsNotNone(a)
      outs.append((v, a))
      v += a * self.DT  # the car does what's asked
    nat = self.dc.natural_accel
    for vv, a in outs:
      if vv < cap - 1.0:
        self.assertAlmostEqual(a, nat(vv, math.radians(-5.0)), places=1)  # neither pedal
      self.assertGreaterEqual(a, -0.5)
    self.assertLess(v, cap + 0.05)
    self.assertGreater(v, cap - 0.3)  # held near the cap, braking only there

  def test_after_the_hill_it_coasts_back_to_the_set_speed(self):
    c = self._coast()
    v = 27.0
    self.assertIsNotNone(self._step(c, v, -5.0))
    seen = []
    for _ in range(int(60 / self.DT)):
      a = self._step(c, v, 0.0)
      if a is None:
        break
      seen.append(a)
      self.assertGreaterEqual(a, self.dc.natural_accel(v, 0.0) - 1e-6)  # never brakes harder than the road does
      v += a * self.DT
    self.assertTrue(seen)
    self.assertLess(v, 25.0 + self.dc.EXIT_MARGIN + 0.01)  # stock takes the last 0.1 m/s (asks -0.1 there too)
    self.assertIsNone(self._step(c, v, 0.0))

  def test_a_lead_stops_it(self):
    c = self._coast()
    self.assertIsNotNone(self._step(c, 25.5, -5.0))
    # within 3 s
    self.assertIsNone(self._step(c, 25.5, -5.0, lead_present=True, lead_d=60.0, lead_v=26.0))
    # gone: held off another 3 s
    self.assertIsNone(self._step(c, 25.5, -5.0))
    self.t += self.dc.LEAD_HOLD_S
    self.assertIsNotNone(self._step(c, 25.5, -5.0))
    # far but slower: we'd close on it inside 20 s at the cap
    self.assertIsNone(self._step(c, 25.5, -5.0, lead_present=True, lead_d=200.0, lead_v=20.0))
    # far and pulling away: coasting is fine
    c2 = self._coast()
    self.assertIsNotNone(self._step(c2, 25.5, -5.0, lead_present=True, lead_d=200.0, lead_v=30.0))

  def test_driver_lowering_the_set_speed_wins(self):
    c = self._coast()
    self.assertIsNotNone(self._step(c, 26.0, -5.0, v_set=25.0))
    self.assertIsNone(self._step(c, 26.0, -5.0, v_set=23.0))
    self.assertIsNone(self._step(c, 24.0, -5.0, v_set=23.0))   # still above the new set speed: stock brings it down
    self.assertIsNotNone(self._step(c, 23.2, -5.0, v_set=23.0))

  def test_gas_press_hands_back_to_stock_until_the_set_speed(self):
    c = self._coast()
    self.assertIsNotNone(self._step(c, 26.0, -5.0))
    self.assertIsNone(self._step(c, 27.0, -5.0, gas_pressed=True))
    self.assertIsNone(self._step(c, 27.0, -5.0))
    self.assertIsNotNone(self._step(c, 25.1, -5.0))

  def test_off_when_not_engaged_sla_lowering_or_switched_off(self):
    c = self._coast()
    self.assertIsNone(self._step(c, 26.0, -5.0, long_enabled=False))
    self.assertIsNone(self._step(c, 26.0, -5.0, sla_lowering=True))
    self.assertIsNone(self._step(c, 26.0, -5.0, force_decel=True))
    self.assertIsNone(self._step(c, 7.0, -5.0, v_set=7.0))  # below 18 mph
    self.cfg["downhill_coast"] = False
    c2 = self._coast()
    self.assertIsNone(self._step(c2, 26.0, -5.0))

  def test_cap_is_the_configured_percent(self):
    self.cfg["downhill_coast_pct"] = 5.0
    c = self._coast()
    v = 25.0
    for _ in range(int(120 / self.DT)):
      v += self._step(c, v, -5.0) * self.DT
    self.assertLess(v, 25.0 * 1.05 + 0.05)

  def test_back_from_a_fallback_waits_for_the_set_speed(self):
    c = self._coast()
    c.lock_out()
    self.assertIsNone(self._step(c, 26.0, -5.0))
    self.assertIsNotNone(self._step(c, 25.1, -5.0))

  def test_planner_hook(self):
    src = (REPO / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
    self.assertIn("self._apex_fb_coast.run(", src)
    self.assertIn("target=coast_target", src)
    try:
      from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
    except ImportError:
      self.skipTest("needs the built msgq (runs on the comma)")
    stock = lp.get_cruise_accel(25.0, 26.0, 0.0, 0.0, 0.05)
    self.assertEqual(stock, lp.get_cruise_accel(25.0, 26.0, 0.0, 0.0, 0.05, target=None))
    self.assertGreater(lp.get_cruise_accel(25.0, 26.0, 0.0, 0.0, 0.05, target=0.3), stock)

  def _drive_real_planner(self, grade_deg, seconds=60.0, model_accel=0.0, lead=None, offset_deg=1.5):
    """The real LongitudinalPlanner (MPC and all) on a K5 rolling down a hill; the car does what's asked."""
    try:
      from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
      from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
      from opendbc.car.hyundai.interface import CarInterface
      from opendbc.car.hyundai.values import CAR
      from opendbc.car.structs import car
      from openpilot.cereal import log
    except ImportError:
      self.skipTest("needs the built msgq and acados (runs on the comma)")
    CP = CarInterface.get_non_essential_params(CAR.KIA_K5_2021)
    CP.openpilotLongitudinalControl = True
    v_set = 25.0
    with mock.patch.object(lp, "SpeedLimitAssist", None), mock.patch.object(apex, "SLA_ENABLED", False):
      pl = lp.LongitudinalPlanner(CP, init_v=v_set)
    pl._apex_coast.bias = self._bias(offset_deg)
    pl._apex_coast.clock = self._clock
    pl._apex_gps = types.SimpleNamespace(read=lambda: None)
    v, a, vs = v_set, 0.0, []
    for _ in range(int(seconds / self.DT)):
      self.t += self.DT
      radar = log.RadarState()
      if lead is not None:
        radar.leadOne = log.RadarState.LeadData(dRel=lead[0], vLead=lead[1], vRel=lead[1] - v, present=True, status=True, modelProb=1.0)
      model = log.ModelDataV2()
      model.action.desiredAcceleration = model_accel
      cc = car.CarControl()
      cc.orientationNED = [0.0, math.radians(grade_deg + offset_deg), 0.0]
      sm = {'radarState': radar, 'modelV2': model, 'carControl': cc,
            'carState': car.CarState(vEgo=v, aEgo=a, vEgoCluster=v, vCruise=float(v_set * 3.6)),
            'controlsState': log.ControlsState(longControlState=LongCtrlState.pid),
            'selfdriveState': log.SelfdriveState(enabled=True), 'vehicleParameters': log.VehicleParameters()}
      pl.update(sm)
      a = float(pl.output_a_target)
      v += a * self.DT
      vs.append(v)
    return pl, vs

  def test_real_planner_rolls_downhill_and_holds_the_cap(self):
    pl, vs = self._drive_real_planner(-5.0, model_accel=0.1)
    self.assertFalse(pl._apex_fb_coast.tripped)
    self.assertGreater(max(vs), 25.0 * 1.08)
    self.assertLess(max(vs), 25.0 * 1.10 + 0.3)

  def test_real_planner_stock_on_the_flat_and_behind_a_lead(self):
    _, vs = self._drive_real_planner(0.0, seconds=20.0, model_accel=0.1)
    self.assertLess(max(vs), 25.3)
    _, vs = self._drive_real_planner(-5.0, seconds=30.0, model_accel=0.1, lead=(55.0, 25.0))
    self.assertLess(max(vs), 25.5)

  def test_real_planner_still_slows_for_the_model(self):
    _, vs = self._drive_real_planner(-5.0, seconds=20.0, model_accel=-0.8)
    self.assertLess(vs[-1], 25.0 - 3.0)  # a curve or stop the model brakes for still wins

class TestDashSpeed(unittest.TestCase):
  def test_max_means_the_number_shown(self):
    self.assertAlmostEqual(apex.displayed_set_speed(96.0, False), 60 * 0.44704)   # 60 mph in 1.6 kph steps
    self.assertAlmostEqual(apex.displayed_set_speed(100.0, True), 100 / 3.6)

  def test_learns_how_far_the_dash_reads_high(self):
    cs = apex.ClusterSpeed(0.05)
    self.assertEqual(cs.ratio, 1.0)
    true = 26.0
    for i in range(2400):  # 2 minutes at 20 Hz, dash in whole mph like the K5
      dash_mph = math.floor(true * 1.015 / 0.44704 + 0.62 * (i % 3) / 2)
      cs.update(true, dash_mph * 0.44704)
    self.assertGreater(cs.ratio, 1.005)
    self.assertLess(cs.ratio, 1.03)
    self.assertLess(60 * 0.44704 / cs.ratio, 60 * 0.44704)  # holds the true speed a little under MAX

  def test_never_speeds_up_and_ignores_junk(self):
    cs = apex.ClusterSpeed(0.05)
    for _ in range(500):
      cs.update(26.0, 25.0)         # dash under true speed: never go faster than MAX
    self.assertEqual(cs.ratio, 1.0)
    cs2 = apex.ClusterSpeed(0.05)
    for v, c in ((26.0, 40.0), (3.0, 4.0), (float("nan"), 26.0), (26.0, 0.0)):
      cs2.update(v, c)
    self.assertEqual(cs2.n, 0)
    for _ in range(2000):
      cs2.update(26.0, 26.0 * 1.09)
    self.assertEqual(cs2.ratio, apex.CLUSTER_RATIO_MAX)


class TestDriveUpload(unittest.TestCase):
  def _segment(self, root, name, age=120.0):
    d = Path(root) / name
    d.mkdir()
    for f, size in (("rlog.zst", 100), ("qlog.zst", 10), ("dcamera.hevc", 50), ("fcamera.hevc", 500)):
      (d / f).write_bytes(os.urandom(size))
    t = time.time() - age
    for p in [d, *d.iterdir()]:
      os.utime(p, (t, t))
    return d

  def setUp(self):
    from openpilot.apex import drive_upload as du
    self.du = du
    self.marks = set()
    self._p = [mock.patch.object(du, "is_uploaded", lambda p: p in self.marks),
               mock.patch.object(du, "mark_uploaded", lambda p: self.marks.add(p))]
    for p in self._p:
      p.start()

  def tearDown(self):
    for p in self._p:
      p.stop()

  def test_finished_segments_only_and_never_the_cabin(self):
    du = self.du
    with tempfile.TemporaryDirectory() as root:
      self._segment(root, "000001a3--abcdef0123--0")
      self._segment(root, "000001a3--abcdef0123--1", age=5.0)  # still being written
      locked = self._segment(root, "000001a3--abcdef0123--2")
      (locked / "rlog.lock").write_text("")
      todo = du.pending_segments(root)
      self.assertEqual([(r, n) for r, n, _ in todo], [("000001a3--abcdef0123", 0)])
      files = du.segment_files(todo[0][2])
      self.assertEqual(files, ["rlog.zst", "qlog.zst"])
      self.assertIn("fcamera.hevc", du.segment_files(todo[0][2], video=True))
      self.assertNotIn("dcamera.hevc", du.segment_files(todo[0][2], video=True))

  def test_upload_protocol_and_mark(self):
    du = self.du
    calls = []

    class Resp:
      status_code = 200
      def raise_for_status(self):
        pass
      def json(self):
        return {"ok": True}

    class Session:
      headers: dict = {}
      def request(self, method, url, **kw):
        calls.append((method, url.split("/segments/")[1], kw.get("json"), len(kw.get("data") or b"")))
        return Resp()

    with tempfile.TemporaryDirectory() as root:
      seg = self._segment(root, "000001a3--abcdef0123--0")
      cfg = {"endpoint": "https://drives.example.test", "token": "t"}
      self.assertTrue(du.upload_segment("000001a3--abcdef0123", 0, str(seg), cfg, {"commit": "", "version": "x"}, session=Session()))
      self.assertEqual(calls[0][0], "PUT")
      self.assertEqual([a["name"] for a in calls[0][2]["artifacts"]], ["rlog.zst", "qlog.zst"])
      self.assertEqual([(m, u, n) for m, u, _, n in calls[1:]],
                       [("PUT", "000001a3--abcdef0123/0/files/rlog.zst/0", 100), ("PUT", "000001a3--abcdef0123/0/files/qlog.zst/0", 10),
                        ("POST", "000001a3--abcdef0123/0/complete", 0)])
      self.assertIn(str(seg), self.marks)

  def test_waits_for_car_off_and_wifi(self):
    du = self.du
    with tempfile.TemporaryDirectory() as root, tempfile.TemporaryDirectory() as cfgdir:
      self._segment(root, "000001a3--abcdef0123--0")
      cfg = Path(cfgdir) / "cloud.json"
      uploads = []
      gate_open = [False]
      up = du.Uploader(root, lambda: gate_open[0], {}, upload=lambda *a, **k: uploads.append(a) or True,
                       config_paths=(cfg,), status_path=Path(cfgdir) / "status.json", settings=lambda: {})
      self.assertEqual(up.step(), du.IDLE_S)  # not linked
      self.assertFalse(du.read_status(Path(cfgdir) / "status.json")["linked"])
      du.save_config("https://drives.example.test", "secret", cfg)
      self.assertEqual(oct(cfg.stat().st_mode & 0o777), "0o600")
      up.step()
      self.assertEqual(uploads, [])            # car on or no Wi-Fi
      gate_open[0] = True
      self.assertEqual(up.step(), 0.0)
      self.assertEqual(len(uploads), 1)
      self.assertNotIn("secret", (Path(cfgdir) / "status.json").read_text())

  def test_expiry_waits_for_upload_only_when_linked(self):
    du = self.du
    with tempfile.TemporaryDirectory() as root:
      self._segment(root, "000001a3--abcdef0123--0")
      dirs = ["000001a3--abcdef0123--0"]
      with mock.patch.object(du, "linked", lambda: False):
        self.assertEqual(du.awaiting_upload(root, dirs, {"000001a3--abcdef0123"}), set())
      with mock.patch.object(du, "linked", lambda: True):
        self.assertEqual(du.awaiting_upload(root, dirs, {"000001a3--abcdef0123"}), {"000001a3--abcdef0123"})
        self.marks.add(os.path.join(root, dirs[0]))
        self.assertEqual(du.awaiting_upload(root, dirs, {"000001a3--abcdef0123"}), set())


class TestHudAndAlerts(unittest.TestCase):
  def _fake_ui(self, log):
    fake_rl = types.SimpleNamespace(
      Color=lambda *a: a, Vector2=lambda x, y: (x, y),
      Rectangle=lambda x, y, w, h: types.SimpleNamespace(x=x, y=y, width=w, height=h),
      WHITE=(255, 255, 255, 255),
      **{n: (lambda n: lambda *a: log.append((n, a)))(n) for n in (
        "draw_rectangle_rounded", "draw_rectangle_rounded_lines_ex", "draw_circle_v", "draw_ring",
        "draw_triangle_fan", "draw_rectangle", "draw_text_ex")},
    )
    fake_app = types.SimpleNamespace(FontWeight=types.SimpleNamespace(BOLD=1, SEMI_BOLD=2),
                                     gui_app=types.SimpleNamespace(font=lambda w: None))
    fake_tm = types.SimpleNamespace(measure_text_cached=lambda f, t, s: types.SimpleNamespace(x=len(t) * s * 0.5, y=s))
    return {"raylib_nb": fake_rl, "openpilot.system.ui.lib.application": fake_app, "openpilot.system.ui.lib.text_measure": fake_tm}

  def test_speed_limit_sign_states(self):
    from openpilot.apex.sla.shm import SlaSnapshot
    log = []
    sys.modules.pop("openpilot.apex.hud.widgets", None)
    with mock.patch.dict(sys.modules, self._fake_ui(log)):
      from openpilot.apex.hud import widgets
      ov = widgets.ApexHudOverlays()
      rect = types.SimpleNamespace(x=0, y=0, width=2160, height=1080)
      mph = 0.44704

      def draw(snap, now=100.0):
        log.clear()
        with mock.patch.object(widgets, "read_sla_state", lambda: snap):
          ov._sla_t = -1.0
          ov._draw_sla_sign(rect, False, now)
        return [a[1] for n, a in log if n == "draw_text_ex"]

      texts = draw(SlaSnapshot(valid=True, state="inactive", speed_limit=45 * mph, next_limit=30 * mph, next_distance=180.0))
      self.assertEqual(texts[:3], ["SPEED", "LIMIT", "45"])   # labelled, like the real sign
      self.assertIn("30", texts)                              # next limit inside the sign
      self.assertIn("600 ft", texts)
      self.assertNotIn("SLA", texts)
      asking = draw(SlaSnapshot(valid=True, state="preActive", speed_limit=45 * mph, req_minus=True, pre_active_left=1.0))
      self.assertEqual(asking, ["SPEED", "LIMIT", "45"])  # no words added while asking: outline, arrow, bar
      self.assertEqual(sum(1 for n, _ in log if n == "draw_triangle_fan"), 1)
      on = draw(SlaSnapshot(valid=True, state="active", speed_limit=45 * mph, ratio=0.11), now=200.0)
      self.assertIn("SLA", on)
      self.assertIn("+11%", on)
      self.assertEqual(draw(SlaSnapshot(valid=False)), [])
      self.assertEqual(widgets.format_distance(1700.0, False), "1.1 mi")
      self.assertEqual(widgets.format_distance(20.0, False), "Near")
    sys.modules.pop("openpilot.apex.hud.widgets", None)

  def _edge_glow(self, log):
    fake_rl = types.SimpleNamespace(
      Color=lambda *a: a,
      Rectangle=lambda x, y, w, h: types.SimpleNamespace(x=x, y=y, width=w, height=h),
      draw_rectangle_lines_ex=lambda r, w, col: log.append(col),
      draw_rectangle_gradient_h=lambda *a: None,
    )
    mods = self._fake_ui([])
    mods["raylib_nb"] = fake_rl
    names = ("openpilot.apex.hud", "openpilot.apex.hud.edge_glow", "openpilot.apex.hud.widgets")
    for n in names:
      sys.modules.pop(n, None)
    with mock.patch.dict(sys.modules, mods):
      import importlib
      edge_glow = importlib.import_module("openpilot.apex.hud.edge_glow")
    for n in names:
      sys.modules.pop(n, None)
    return edge_glow, fake_rl

  def test_resume_glow_fills_toward_steering_and_snaps_on(self):
    from openpilot.apex.lateral.resume_shm import ResumeSnapshot
    eg, _ = self._edge_glow([])
    snap = [ResumeSnapshot(valid=True, active=False)]
    g = eg.ResumeGlow(reader=lambda: snap[0])

    def step(now, lat=False, long=True, override=False):
      g._read_t = None
      return g.update(now, lat_active=lat, long_active=long, override=override)

    self.assertIsNone(step(10.0))                                     # outside the window: the normal glow
    snap[0] = ResumeSnapshot(valid=True, active=True, fill=0.0)
    rgb, a = step(20.0)
    self.assertEqual(rgb, eg.COLOR_OVERRIDE)                          # 0%: gray, as while you steer the turn
    self.assertEqual(a, eg.GLOW_ALPHA)
    snap[0] = ResumeSnapshot(valid=True, active=True, fill=0.5)
    for i in range(10):
      rgb, _ = step(20.05 + i * 0.05)
    self.assertEqual(rgb, eg._lerp_rgb(eg.COLOR_OVERRIDE, eg.COLOR_FULL, eg.RESUME_WAIT_MAX * 0.5))
    snap[0] = ResumeSnapshot(valid=True, active=True, fill=1.0)
    for i in range(10):
      rgb, _ = step(21.0 + i * 0.05)
    self.assertNotEqual(rgb, eg.COLOR_FULL)                           # never the steering color before it steers
    # released: hold until carControl shows steering, then the snap: brighter, settling into the steering color
    snap[0] = ResumeSnapshot(valid=True, active=False, fill=1.0, resumed_at=22.0)
    self.assertEqual(step(22.02)[0], rgb)
    rgb, a = step(22.05, lat=True)
    self.assertEqual(rgb, eg.SNAP_FULL)
    self.assertGreater(a, eg.GLOW_ALPHA)
    rgb, a = step(22.05 + eg.SNAP_S * 0.5, lat=True)
    self.assertNotIn(rgb, (eg.SNAP_FULL, eg.COLOR_FULL))
    self.assertIsNone(step(22.06 + eg.SNAP_S, lat=True))              # back to the normal glow
    # no ACC: deep blue to the lateral-only cyan
    snap[0] = ResumeSnapshot(valid=True, active=True, fill=0.0)
    self.assertEqual(step(30.0, long=False)[0], eg.COLOR_DISENGAGED)
    snap[0] = ResumeSnapshot(valid=True, active=False, resumed_at=30.5)
    self.assertEqual(step(30.55, lat=True, long=False)[0], eg.SNAP_LAT)
    # the blinker came back on (no resume): straight back to the normal glow, no snap
    snap[0] = ResumeSnapshot(valid=True, active=True, fill=0.4)
    step(40.0)
    snap[0] = ResumeSnapshot(valid=True, active=False, resumed_at=30.5)
    self.assertIsNone(step(40.05))
    # resumed but carControl never steers: let go after the hold, no snap
    snap[0] = ResumeSnapshot(valid=True, active=True, fill=0.9)
    step(50.0)
    snap[0] = ResumeSnapshot(valid=True, active=False, resumed_at=50.1)
    self.assertIsNotNone(step(50.1))
    self.assertIsNone(step(50.1 + eg.RESUME_LAT_WAIT_S + 0.01))
    self.assertIsNone(step(50.6, lat=True))
    # stale data: normal glow
    snap[0] = ResumeSnapshot(valid=False, active=True, fill=0.5)
    self.assertIsNone(step(60.0))

  def test_edge_glow_draws_the_resume_color_and_survives_a_broken_reader(self):
    from openpilot.apex.lateral.resume_shm import ResumeSnapshot
    log = []
    eg, fake_rl = self._edge_glow(log)
    rect = fake_rl.Rectangle(0, 0, 2160, 1080)
    kw = dict(lat_active=False, long_active=True, override=False, left_blinker=False, right_blinker=False,
              left_bsd=False, right_bsd=False)
    glow = eg.EdgeGlow(resume_reader=lambda: ResumeSnapshot(valid=True, active=True, fill=0.0))
    glow.render(rect, time_s=1.0, **kw)
    self.assertIn(eg.COLOR_OVERRIDE, {c[:3] for c in log})
    log.clear()

    def broken():
      raise OSError("no shm")
    glow = eg.EdgeGlow(resume_reader=broken)
    glow.render(rect, time_s=1.0, **kw)
    self.assertIn(eg.COLOR_LONG_ONLY, {c[:3] for c in log})          # the normal status color

  def test_widgets_have_no_resume_meter(self):
    src = (Path(__file__).resolve().parents[1] / "hud" / "widgets.py").read_text()
    self.assertNotIn("resume", src.lower())                           # the glow shows it, no extra element

  def test_follow_line_geometry_and_tint(self):
    # Test pure functions without requiring a display context
    fake_rl = types.SimpleNamespace(Color=lambda *a: a, Vector2=lambda *a: a, Rectangle=lambda *a: a)
    fake_app = types.SimpleNamespace(FontWeight=types.SimpleNamespace(BOLD=1, SEMI_BOLD=2), gui_app=None)
    fake_tm = types.SimpleNamespace(measure_text_cached=None)
    with mock.patch.dict(sys.modules, {
      "raylib_nb": fake_rl,
      "openpilot.system.ui.lib.application": fake_app,
      "openpilot.system.ui.lib.text_measure": fake_tm,
    }):
      from openpilot.apex.hud.follow_line import follow_line_segment, tint_for
      pts = np.array([[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [40.0, 2.0, 0.0]])
      seg = follow_line_segment(pts, 20.0, half_width=1.5)
      self.assertIsNotNone(seg)
      left, right = seg
      self.assertAlmostEqual(np.linalg.norm(left - right), 3.0, places=4)
      self.assertEqual(tint_for(30.0, False, 10.0), 0.0)
      self.assertEqual(tint_for(30.0, True, 35.0), 0.0)
      self.assertAlmostEqual(tint_for(30.0, True, 22.5), 0.5)
      self.assertEqual(tint_for(30.0, True, 10.0), 1.0)

  def test_quiet_alerts_never_silence_critical(self):
    fake_rl = types.SimpleNamespace(Color=lambda *a: a, Vector2=lambda *a: a, Rectangle=lambda *a: a)
    fake_app = types.SimpleNamespace(FontWeight=types.SimpleNamespace(BOLD=1, SEMI_BOLD=2), gui_app=None)
    fake_tm = types.SimpleNamespace(measure_text_cached=None)
    with mock.patch.dict(sys.modules, {
      "raylib_nb": fake_rl,
      "openpilot.system.ui.lib.application": fake_app,
      "openpilot.system.ui.lib.text_measure": fake_tm,
    }):
      from openpilot.apex.hud.widgets import is_quiet_alert
      self.assertTrue(is_quiet_alert("preLaneChangeLeft/warning", status=0))
      self.assertTrue(is_quiet_alert("personalityChanged/warning", status=0))
      self.assertFalse(is_quiet_alert("fcw/warning", status=1))
      self.assertFalse(is_quiet_alert("preLaneChangeLeft/warning", status=2))  # critical never silenced

  def test_big_model_icon_only_draws_when_big_active(self):
    circles = []
    fans = []
    fake_rl = types.SimpleNamespace(
      Color=lambda *a: a,
      Vector2=lambda x, y: (x, y),
      Rectangle=lambda x, y, w, h: types.SimpleNamespace(x=x, y=y, width=w, height=h),
      draw_circle_v=lambda pos, r, col: circles.append((pos, r, col)),
      draw_triangle_fan=lambda pts, cnt, col: fans.append((pts, cnt, col)),
      WHITE=(255, 255, 255, 255),
    )
    fake_app = types.SimpleNamespace(
      FontWeight=types.SimpleNamespace(BOLD=1, SEMI_BOLD=2),
      gui_app=types.SimpleNamespace(font=lambda w: None),
    )
    fake_tm = types.SimpleNamespace(measure_text_cached=lambda *a: types.SimpleNamespace(x=10, y=10))
    sys.modules.pop("openpilot.apex.hud.widgets", None)
    with mock.patch.dict(sys.modules, {
      "raylib_nb": fake_rl,
      "openpilot.system.ui.lib.application": fake_app,
      "openpilot.system.ui.lib.text_measure": fake_tm,
    }):
      from openpilot.apex.hud.widgets import ApexHudOverlays
      ov = ApexHudOverlays()
      rect = fake_rl.Rectangle(0, 0, 2160, 1080)  # comma 3X resolution

      class _FakeSM(dict):
        def __init__(self, big, alive=True, seen=True):
          super().__init__(modelV2=types.SimpleNamespace(big=big))
          self.alive = {"modelV2": alive}
          self.seen = {"modelV2": seen}

      # Small model -> icon stays completely hidden
      ov._draw_big_model_icon(rect, _FakeSM(big=False))
      self.assertEqual(len(circles), 0)
      self.assertEqual(len(fans), 0)

      # Stale/dead modelV2 -> icon stays hidden
      ov._draw_big_model_icon(rect, _FakeSM(big=True, alive=False))
      self.assertEqual(len(circles), 0)
      self.assertEqual(len(fans), 0)

      # Big model active -> draws top-right medallion + 4-point spark via draw_triangle_fan (CCW on screen)
      ov._draw_big_model_icon(rect, _FakeSM(big=True, alive=True))
      self.assertEqual(len(circles), 4)
      self.assertEqual(len(fans), 4)
      for pts, cnt, _ in fans:
        self.assertEqual(cnt, 3)
        (x1, y1), (x2, y2), (x3, y3) = pts
        cross = (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1)
        self.assertLess(cross, 0.0, "raylib draw_triangle_fan requires visual CCW winding")


class TestJetlinkShadowUpgrade(unittest.TestCase):
  def test_adapter_key_storage_without_params_keys_h(self):
    from openpilot.apex.jetlink import adapter as jl
    from jetlink.openpilot.settings import FileParams, Settings
    from jetlink.openpilot.interface import Keys
    with tempfile.TemporaryDirectory() as td:
      jl_dir = Path(td) / "jetlink"
      real_params = Path(td) / "params"
      real_params.mkdir()
      (real_params / "IsOffroad").write_text("1")
      with mock.patch.object(jl, "JETLINK_STATE_DIR", jl_dir):
        jl.ensure_jetlink_dir(real_params)
        keys = Keys(link="JetlinkMode", offroad="IsOffroad", progress="JetlinkProgress",
                    spec="JetlinkSpec", big_model="JetlinkModel", charge_phone="JetlinkChargePhone")
        settings = Settings(FileParams(jl_dir), keys)
        self.assertEqual(settings.mode(), "usb")
        self.assertTrue(settings.offroad())

        # JSON dict keys must survive storage as real dicts (not Python repr strings)
        spec = {"sha": "abc123", "engine": "tensorrt"}
        jl._write_apex_key("JetlinkSpec", spec)
        self.assertEqual(jl._read_apex_key("JetlinkSpec"), spec)

        jl._write_apex_key("JetlinkMode", "0")
        self.assertFalse(jl.link_on())
        jl._remove_apex_key("JetlinkMode")

  def test_shadow_upgrade_installs_and_swaps_silently_while_engaged(self):
    import logging
    from jetlink.openpilot import joining
    from openpilot.apex.jetlink import upgrade

    upgrade.install()
    self.assertTrue(getattr(joining.JoiningModelState, "_apex", False))

    class _FakeModel:
      def __init__(self, label: str):
        self.label = label
        self.chestnut = (label == "big")
        self.lat_delay = 0.2
        self.held = False
        self.behind = ""
        self.runs = 0
        self.closed = False

      def prepare(self, bufs, transforms, inputs):
        pass

      def send(self, block):
        pass

      def end(self, after_enqueue):
        self.runs += 1
        return {"model": self.label}

      def run(self, bufs, transforms, inputs, after_enqueue=None):
        self.runs += 1
        return {"model": self.label}

      def close(self):
        self.closed = True

    small = _FakeModel("small")
    big = _FakeModel("big")
    import threading
    block_connect = threading.Event()
    progress = types.SimpleNamespace(report=lambda *a, **kw: None, clear=lambda: None)
    jm = joining.JoiningModelState(
      small,
      connect=lambda *a: (block_connect.wait(2.0), None)[1],
      build=lambda client, spec: big,
      progress=progress,
      log=logging.getLogger("test"),
      in_control=lambda: True,
    )
    jm._small_frames = joining.SMALL_WARMUP_FRAMES
    jm._joined = ("fake-client", "fake-spec")
    jm._available = True

    # Run shadow warmup for 40 frames while engaged -> small drives, then big silently takes over
    try:
      with mock.patch.object(upgrade, "window_ok", return_value=True):
        for i in range(upgrade.SHADOW_FRAMES + 2):
          out = jm.run({}, {}, {})
          if i < upgrade.SHADOW_FRAMES:
            self.assertEqual(out["model"], "small")
        self.assertTrue(jm.chestnut)
        self.assertEqual(jm.handovers, 1)
        out_after = jm.run({}, {}, {})
        self.assertEqual(out_after["model"], "big")
    finally:
      block_connect.set()
      jm.close()


class TestWebServerAndDrives(unittest.TestCase):
  def test_http_endpoints_and_drive_save(self):
    from openpilot.apex.web import webserver

    async def _run():
      with tempfile.TemporaryDirectory() as td:
        seg = Path(td) / "2026-12-16--12-00-00--0"
        seg.mkdir()
        (seg / "qcamera.ts").write_bytes(b"fake-ts-data")
        with mock.patch.object(webserver, "DATA_ROOT", td):
          server = await asyncio.start_server(webserver._handle_client, "127.0.0.1", 0)
          port = server.sockets[0].getsockname()[1]

          async def req(method: str, path: str, body: bytes = b"", extra_headers: str = ""):
            r, w = await asyncio.open_connection("127.0.0.1", port)
            ct = "Content-Type: application/json\r\n" if body else ""
            hdr = f"{method} {path} HTTP/1.1\r\nHost: localhost\r\n{ct}{extra_headers}Content-Length: {len(body)}\r\n\r\n"
            w.write(hdr.encode() + body)
            await w.drain()
            raw = await r.read()
            w.close()
            await w.wait_closed()
            head, _, payload = raw.partition(b"\r\n\r\n")
            status = int(head.splitlines()[0].split()[1])
            return status, payload

          try:
            st, b = await req("GET", "/api/version")
            self.assertEqual(st, 200)
            self.assertIn("Apex", json.loads(b)["version"])

            st, b = await req("POST", "/api/diagnostics")
            self.assertEqual(st, 200)
            diag = json.loads(b)
            self.assertTrue(diag["ok"], diag["checks"])

            st, b = await req("GET", "/api/drives")
            self.assertEqual(st, 200)
            self.assertEqual(len(json.loads(b)["drives"]), 1)

            st, b = await req("GET", "/api/drives/2026-12-16--12-00-00/hls.m3u8")
            self.assertEqual(st, 200)
            self.assertIn(b"qcamera.ts", b)

            # Cross-origin POST/WS must be blocked (403)
            st, _ = await req("POST", "/api/device/reboot", extra_headers="Origin: http://evil.example\r\n")
            self.assertEqual(st, 403)

            # Onroad and out of Park: reboot/flash must be rejected (409).
            # Park is faked too, and Popen: on the comma the real car state is read (1.1.7 incident:
            # apex-verify on the device, parked, really ran `sudo reboot`).
            with mock.patch.object(webserver, "_is_offroad", return_value=False), \
                 mock.patch.object(webserver, "_is_parked", return_value=False), \
                 mock.patch.object(webserver.subprocess, "Popen") as popen:
              st, _ = await req("POST", "/api/device/reboot")
              self.assertEqual(st, 409)
              st, _ = await req("POST", "/api/flash", b'{"branch":"main"}')
              self.assertEqual(st, 409)
              popen.assert_not_called()

            # Invalid download `what` must be rejected (prevents header injection)
            st, _ = await req("GET", "/api/drives/2026-12-16--12-00-00/download?what=x%0d%0aSet-Cookie:a")
            self.assertEqual(st, 400)

            # Missing route save -> 404 (not 500)
            st, _ = await req("PUT", "/api/drives/2026-01-01--00-00-00/saved", b'{"saved":true}')
            self.assertEqual(st, 404)

            st, _ = await req("PUT", "/api/drives/2026-12-16--12-00-00/saved", b'{"saved":true}')
            self.assertEqual(st, 200)
            # Saved drive cannot be deleted
            st, _ = await req("DELETE", "/api/drives/2026-12-16--12-00-00")
            self.assertEqual(st, 409)
            # Unsave then delete returns segments & bytes matching index.html
            st, _ = await req("PUT", "/api/drives/2026-12-16--12-00-00/saved", b'{"saved":false}')
            self.assertEqual(st, 200)
            st, b = await req("DELETE", "/api/drives/2026-12-16--12-00-00")
            self.assertEqual(st, 200)
            del_res = json.loads(b)
            self.assertEqual(del_res["segments"], 1)
            self.assertGreater(del_res["bytes"], 0)
          finally:
            server.close()
            await server.wait_closed()

    asyncio.run(_run())


class TestK5AndPrebuiltArtifacts(unittest.TestCase):
  def test_k5_mando_radar_and_artifacts(self):
    from opendbc.car.hyundai.values import CAR, HyundaiFlags
    self.assertTrue(bool(CAR.KIA_K5_2021.config.flags & HyundaiFlags.MANDO_RADAR))
    self.assertTrue((REPO / "prebuilt").exists())
    self.assertTrue((REPO / "panda/board/obj/panda_h7.bin.signed").exists())
    self.assertIn("DEBUG", (REPO / "panda/board/obj/version").read_text())


class TestK5RadarQuiet(unittest.TestCase):
  """A radar that goes quiet must not stop radarTracks (1.1.3: commIssue on longitudinalPlan, radarState, driverAssistance)."""

  def _setup(self):
    from opendbc.can import CANPacker
    from opendbc.car import structs
    from opendbc.car.hyundai import radar_interface as ri
    CP = structs.CarParams(carFingerprint="KIA_K5_2021", radarUnavailable=False)
    RI = ri.RadarInterface(CP)
    self.assertIsNotNone(RI.rcp)
    packer = CANPacker("hyundai_kia_mando_front_radar_generated")
    t = [0]

    def radar_frame():
      msgs = []
      for addr in range(ri.RADAR_START_ADDR, ri.RADAR_START_ADDR + ri.RADAR_MSG_COUNT):
        vals = {"STATE": 3, "AZIMUTH": 0.0, "LONG_DIST": 30.0, "REL_SPEED": -1.0} if addr == ri.RADAR_START_ADDR else {"STATE": 0}
        a, dat, _ = packer.make_can_msg(f"RADAR_TRACK_{addr:x}", 1, vals)
        msgs.append((a, dat, 1))
      return msgs

    def step(frames):
      t[0] += 10_000_000
      return RI.update([(t[0], frames)])
    return ri, RI, radar_frame, step

  def test_quiet_radar_keeps_radar_tracks_at_20hz_then_recovers(self):
    ri, RI, radar_frame, step = self._setup()
    for i in range(100):  # radar at 20 Hz
      out = step(radar_frame() if i % 5 == 0 else [])
      if i % 5 == 0:
        self.assertIsNotNone(out)
        self.assertFalse(out.errors.canError)
        self.assertEqual(len(out.points), 1)
    published = []
    for i in range(200):  # radar silent for 2 s
      out = step([])
      if out is not None:
        published.append(i)
        self.assertEqual(len(out.points), 0)
        self.assertFalse(out.errors.canError)
    self.assertTrue(RI.quiet)
    self.assertLessEqual(published[0], ri.RADAR_QUIET_FRAMES)  # nothing missing for longer than 0.2 s
    self.assertTrue(all(b - a == 5 for a, b in zip(published, published[1:], strict=False)))
    out = step(radar_frame())  # radar back: real points again, no CAN error
    self.assertIsNotNone(out)
    self.assertFalse(out.errors.canError)
    self.assertEqual(len(out.points), 1)
    self.assertFalse(RI.quiet)

  def test_radar_summary_is_logged(self):
    ri, RI, radar_frame, step = self._setup()
    with mock.patch.object(ri.carlog, "warning") as warn:
      for i in range(ri.RADAR_LOG_FIRST + ri.RADAR_LOG_EVERY):
        step(radar_frame() if i % 5 == 0 else [])
    lines = [c.args[0] for c in warn.call_args_list if "track states" in c.args[0]]
    self.assertEqual(len(lines), 2)
    self.assertIn("1200 frames", lines[1])  # 60 s at 20 Hz
    self.assertIn("track states {", lines[1])

  def test_normal_radar_gaps_do_not_fall_back(self):
    _, RI, radar_frame, step = self._setup()
    for i in range(300):  # radar at 10 Hz, slower than it ever runs
      out = step(radar_frame() if i % 10 == 0 else [])
      if out is not None:
        self.assertEqual(len(out.points), 1)
    self.assertFalse(RI.quiet)


class TestKeepThePeace(unittest.TestCase):
  """1.1.4: an Apex add-on that fails falls back to stock openpilot for the drive, it never takes a driving process down."""

  def test_fallback_waits_then_comes_back_smoothly(self):
    from openpilot.apex import fallback as fb
    with tempfile.TemporaryDirectory() as td:
      path = Path(td) / "fallbacks.json"
      t = [100.0]
      broken = [True]
      calls, resumes = [], []

      def feature(x):
        calls.append(x)
        if broken[0]:
          raise ZeroDivisionError("boom")
        return x * 2

      f = fb.Fallback("test feature", on_resume=lambda: resumes.append(t[0]), clock=lambda: t[0])
      with mock.patch.object(fb, "SHM_PATH", path):
        self.assertEqual(f.run(feature, 1, fallback=-1), -1)  # fails: stock value
        self.assertTrue(f.tripped)
        t[0] += 1.0
        self.assertEqual(f.run(feature, 2, fallback=-1), -1)  # waiting: not called
        self.assertEqual(calls, [1])
        t[0] += 1.1
        self.assertEqual(f.run(feature, 3, fallback=-1), -1)  # tried after 2 s, still broken
        self.assertEqual(calls, [1, 3])
        self.assertEqual(len(resumes), 1)
        t[0] += 4.0
        self.assertEqual(f.run(feature, 4, fallback=-1), -1)  # the second wait is 5 s
        self.assertEqual(calls, [1, 3])
        broken[0] = False
        t[0] += 1.1
        self.assertEqual(f.run(feature, 5, fallback=-1), 10)  # back, after on_resume lined it up
        self.assertFalse(f.tripped)
        self.assertEqual(len(resumes), 2)
        got = fb.read_fallbacks(path)
        self.assertEqual(got[0]["name"], "test feature")
        self.assertIn("ZeroDivisionError", got[0]["error"])
        self.assertTrue(got[0]["back"])
        self.assertEqual(got[0]["count"], 2)
        t[0] += fb.HEALTHY_S
        f.run(feature, 6)
        self.assertEqual(f.failures, 0)  # a clean minute: the next wait starts at 2 s again

  def test_fallback_rejects_non_finite(self):
    from openpilot.apex import fallback as fb
    with mock.patch.object(fb, "record"):
      f = fb.Fallback("nan feature")
      self.assertEqual(f.run(lambda: float("nan"), fallback=1.5), 1.5)
      self.assertTrue(f.tripped)

  def test_radar_bus_errors_are_camera_only_not_can_error(self):
    from opendbc.can import CANPacker
    from opendbc.car import structs
    from opendbc.car.hyundai import radar_interface as ri
    RI = ri.RadarInterface(structs.CarParams(carFingerprint="KIA_K5_2021", radarUnavailable=False))
    packer = CANPacker("hyundai_kia_mando_front_radar_generated")
    t = [0]

    def frame(skip=()):
      out = []
      for addr in range(ri.RADAR_START_ADDR, ri.RADAR_START_ADDR + ri.RADAR_MSG_COUNT):
        if addr in skip:
          continue
        vals = {"STATE": 3, "AZIMUTH": 0.0, "LONG_DIST": 30.0, "REL_SPEED": -1.0} if addr == ri.RADAR_START_ADDR else {"STATE": 0}
        a, dat, _ = packer.make_can_msg(f"RADAR_TRACK_{addr:x}", 1, vals)
        out.append((a, dat, 1))
      return out

    outs = []
    for i in range(400):
      t[0] += 10_000_000
      skip = (ri.RADAR_START_ADDR + 1,) if 100 <= i < 300 else ()  # one track message missing for 2 s
      out = RI.update([(t[0], frame(skip) if i % 5 == 0 else [])])
      if out is not None:
        outs.append((i, out))
    self.assertTrue(all(not o.errors.canError for _, o in outs))
    self.assertTrue(any(100 <= i < 300 and len(o.points) == 0 for i, o in outs))  # camera-only while the bus is bad
    self.assertEqual(len(outs[-1][1].points), 1)  # points back after
    self.assertEqual(RI.bad_frames, 0)

  def _torque(self):
    from opendbc.car.hyundai.interface import CarInterface
    from opendbc.car.structs import car
    from opendbc.car.vehicle_model import VehicleModel
    from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
    CPs = CarInterface.get_non_essential_params("KIA_K5_2021")
    CP = CPs.as_reader()
    lac = LatControlTorque(CP, CarInterface(CPs), 0.01)
    VM = VehicleModel(CP)
    params = types.SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
    cs = car.CarState.new_message(vEgo=20.0, steeringAngleDeg=1.0)
    return lac, lambda: lac.update(True, cs, VM, params, False, 0.002, False, 0.2)

  def test_torque_filters_fall_back_to_stock_controller(self):
    from openpilot.apex import fallback as fb
    from openpilot import apex
    if not apex.LATERAL_FILTERS_ENABLED:
      self.skipTest("lateral filters off")
    lac, step = self._torque()
    for _ in range(50):
      step()
    stock, _ = self._torque()
    stock.apex_filters = False
    with mock.patch.object(fb, "record"), mock.patch.object(lac._bump_damper, "update", side_effect=RuntimeError("bug")):
      buf_len = len(lac.lat_accel_request_buffer)
      torque, _, pid_log = step()
    self.assertFalse(lac.apex_filters)
    self.assertTrue(math.isfinite(torque))
    self.assertTrue(pid_log.active)
    self.assertEqual(len(lac.lat_accel_request_buffer), buf_len)
    for _ in range(20):  # keeps steering with the stock controller
      torque, _, _ = step()
      self.assertTrue(math.isfinite(torque))
      self.assertFalse(lac.apex_filters)
    t = lac._apex_fallback._retry_at + 0.01
    lac._apex_fallback.clock = lambda: t
    with mock.patch.object(fb, "record"):
      torque, _, _ = step()  # the wait is over: the filters run again, starting neutral
    self.assertTrue(lac.apex_filters)
    self.assertFalse(lac._apex_fallback.tripped)
    self.assertTrue(math.isfinite(torque))

  def test_torque_nan_falls_back(self):
    from openpilot.apex import fallback as fb
    from openpilot import apex
    if not apex.LATERAL_FILTERS_ENABLED:
      self.skipTest("lateral filters off")
    lac, step = self._torque()
    with mock.patch.object(fb, "record"), mock.patch.object(lac._eps_governor, "update", return_value=float("nan")):
      torque, _, _ = step()
    self.assertFalse(lac.apex_filters)
    self.assertTrue(math.isfinite(torque))

  def test_mads_fail_safe_publishes_stock_steering(self):
    from openpilot.apex import mads
    with tempfile.TemporaryDirectory() as td, mock.patch.object(mads, "MADS_SHM_PATH", Path(td) / "mads"):
      mc = mads.MadsController(types.SimpleNamespace(passive=False))
      mc.enabled = mc.active = True
      mc.fail_safe(main_on=True, long_enabled=False)
      self.assertFalse(mc.enabled or mc.active)
      mc.refresh_config()  # the config thread must not turn it back on while it's down
      self.assertFalse(mc.feature_enabled)
      snap = mads.read_mads_state()
      self.assertTrue(snap.ts > 0.0)
      self.assertFalse(snap.feature_enabled)  # controlsd then steers like stock openpilot: with ACC only

  def test_driving_processes_guard_apex_hooks(self):
    src = {p: (REPO / p).read_text() for p in (
      "openpilot/selfdrive/controls/controlsd.py", "openpilot/selfdrive/controls/lib/longitudinal_planner.py",
      "openpilot/selfdrive/controls/plannerd.py", "openpilot/selfdrive/car/cruise.py",
      "openpilot/selfdrive/selfdrived/selfdrived.py", "openpilot/selfdrive/ui/onroad/augmented_road_view.py",
      "openpilot/selfdrive/ui/onroad/alert_renderer.py", "openpilot/selfdrive/controls/lib/desire_helper.py",
      "openpilot/selfdrive/modeld/modeld.py")}
    for p, text in src.items():
      self.assertTrue("Fallback" in text or "_fb_" in text or "apex.fallback" in text, p)
    self.assertIn("self.apex_fb_blinker.run(", src["openpilot/selfdrive/controls/controlsd.py"])
    self.assertIn("self._apex_fb_sla.run(", src["openpilot/selfdrive/controls/lib/longitudinal_planner.py"])
    self.assertIn("self.mads.fail_safe(", src["openpilot/selfdrive/selfdrived/selfdrived.py"])
    self.assertIn("apex_picked", src["openpilot/selfdrive/modeld/modeld.py"])


class TestRevive(unittest.TestCase):
  """1.1.5: processes that crash mid-drive are started again after a short wait."""

  class _Proc:
    def __init__(self, name):
      self.name = name
      self.shutting_down = False
      self.proc = types.SimpleNamespace(exitcode=None)
      self.started = 0

    def stop(self, block=True):
      if self.proc is not None and self.proc.exitcode is not None:
        self.proc = None

    def start(self):
      if self.proc is None:
        self.proc = types.SimpleNamespace(exitcode=None)
        self.started += 1

  def _run(self, rv, p):
    if rv.check(p):
      p.start()
      return True
    p.start()
    return False

  def test_crashed_process_is_started_again_with_backoff(self):
    from openpilot.apex import revive
    t = [0.0]
    rv = revive.Reviver(clock=lambda: t[0])
    p = self._Proc("controlsd")
    with mock.patch.object(revive, "_note"), mock.patch.object(revive, "_log"):
      self.assertFalse(self._run(rv, p))  # running
      p.proc.exitcode = 1  # crash
      self.assertFalse(self._run(rv, p))  # noticed, waits 1 s
      self.assertEqual(p.started, 0)
      t[0] += 1.0
      self.assertTrue(self._run(rv, p))
      self.assertEqual(p.started, 1)
      t[0] += 3.0
      p.proc.exitcode = 1  # crashes again soon: waits 2 s
      self._run(rv, p)
      t[0] += 1.5
      self.assertFalse(self._run(rv, p))
      t[0] += 0.6
      self.assertTrue(self._run(rv, p))
      self.assertEqual(p.started, 2)
      t[0] += revive.HEALTHY_S + 1  # runs a clean minute: the wait starts over at 1 s
      self._run(rv, p)
      p.proc.exitcode = -11
      self._run(rv, p)
      t[0] += 1.0
      self.assertTrue(self._run(rv, p))

  def test_only_safe_processes_and_never_a_stopped_one(self):
    from openpilot.apex import revive
    for name in ("card", "pandad", "camerad", "sensord", "loggerd", "jetlinkd"):
      self.assertNotIn(name, revive.REVIVE)
    for name in ("controlsd", "plannerd", "radard", "selfdrived", "modeld", "ui", "apex_web"):
      self.assertIn(name, revive.REVIVE)
    t = [0.0]
    rv = revive.Reviver(clock=lambda: t[0])
    card = self._Proc("card")
    card.proc.exitcode = 1
    t[0] += 100
    with mock.patch.object(revive, "_note"), mock.patch.object(revive, "_log"):
      self.assertFalse(rv.check(card))  # stays dead, as in stock
      p = self._Proc("plannerd")
      p.shutting_down = True  # manager is stopping it on purpose
      p.proc.exitcode = 0
      t[0] += 100
      self.assertFalse(rv.check(p))

  def test_manager_and_modeld_wiring(self):
    proc_src = (REPO / "openpilot/system/manager/process.py").read_text()
    self.assertIn("_apex_reviver.check(p)", proc_src)
    self.assertIn("os.environ[_APEX_REVIVED]", proc_src)
    modeld = (REPO / "openpilot/selfdrive/modeld/modeld.py").read_text()
    self.assertIn('not os.environ.get("APEX_REVIVED")', modeld)  # a revived modeld never cycles onroad

  def test_mads_resume_keeps_what_is_steering(self):
    from openpilot.apex import mads
    with tempfile.TemporaryDirectory() as td, mock.patch.object(mads, "MADS_SHM_PATH", Path(td) / "mads"):
      mc = mads.MadsController(types.SimpleNamespace(passive=False))
      mc.fail_safe(main_on=True, long_enabled=True)
      mc.resume(steering=True)  # ACC on: stock was steering, MADS keeps it armed
      self.assertTrue(mc.lat_armed and mc.feature_enabled and not mc.failed)
      mc.fail_safe(main_on=True, long_enabled=False)
      mc.resume(steering=False)  # nothing was steering: stays off until the LFA button
      self.assertFalse(mc.lat_armed)

  def test_retries_look_up_the_current_instance(self):
    planner = (REPO / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
    self.assertIn("lambda **kw: self._apex_sla.update(**kw)", planner)
    self.assertIn("drain_sla_buttons(0)", planner)  # a fresh SLA doesn't replay old presses


if __name__ == "__main__":
  unittest.main()
