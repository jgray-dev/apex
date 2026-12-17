#!/usr/bin/env python3
"""apex: MADS lateral permission on the 2021 K5. Every row is a press sequence that failed or could fail on the road."""
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py

ALT_EXP_MADS = 1 << 5
LFA, MAIN, RES, SET, CANCEL = "lfa", "main", 1, 2, 4


class MadsBase(unittest.TestCase):
  PARAM = 0

  def setUp(self):
    self.packer = CANPackerSafety("hyundai_can_generated")
    self.safety = libsafety_py.libsafety
    self.start()

  def start(self, alt_exp=ALT_EXP_MADS):
    self.t = 0
    self.main = False
    self.cruise = False
    self.brake = False
    self.acc_fault = False
    self.safety.set_timer(0)
    self.safety.init_tests()
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.PARAM)
    self.safety.set_alternative_experience(alt_exp)
    self.cnt = 0
    self.drop = ()
    self.run_bus(2.5)

  def msg(self, name, **values):
    self.safety.safety_rx_hook(self.packer.make_can_msg_safety(name, 0, values))

  def run_bus(self, seconds=0.1, button=None):
    """A live bus: 100 Hz chassis, 50 Hz SCC and buttons, the 1 Hz tick."""
    for _ in range(round(seconds * 100)):
      self.t += 10_000
      self.cnt += 1
      self.safety.set_timer(self.t)
      if "TCS13" not in self.drop:
        self.msg("TCS13", DriverOverride=2 if self.brake else 0, ACCEnable=int(self.acc_fault))
      self.msg("WHL_SPD11", WHL_SPD_FL=50, WHL_SPD_RR=50)
      self.msg("EMS16")
      if self.cnt % 2 == 0:
        self.msg("MDPS12", CR_Mdps_StrColTq=0)
        self.msg("CLU11", CF_Clu_CruiseSwState=button if isinstance(button, int) else 0, CF_Clu_CruiseSwMain=int(button == MAIN))
        self.msg("BCM_PO_11", LDA_BTN=int(button == LFA))
        if not self.PARAM & HyundaiSafetyFlags.LONG:
          self.msg("SCC11", MainMode_ACC=int(self.main))
          self.msg("SCC12", ACCMode=int(self.cruise))
      if self.cnt % 100 == 0:
        self.safety.safety_tick()

  def press(self, button):
    self.run_bus(0.1, button)
    self.run_bus(0.1)

  def steers(self):
    """Would a steering message reach the EPS right now?"""
    self.safety.set_desired_torque_last(0)
    self.safety.set_rt_torque_last(0)
    return bool(self.safety.safety_tx_hook(self.packer.make_can_msg_safety("LKAS11", 0, {"CR_Lkas_StrToqReq": 3, "CF_Lkas_ActToi": 1})))


class TestMadsStockScc(MadsBase):
  def test_nothing_pressed(self):
    self.assertFalse(self.steers())

  def test_main_on_steers_without_cruise(self):
    self.main = True
    self.run_bus()
    self.assertTrue(self.steers())
    self.assertFalse(self.safety.get_controls_allowed())
    self.main = False
    self.run_bus()
    self.assertFalse(self.steers())

  def test_lfa_with_main_off(self):
    self.press(LFA)
    self.assertTrue(self.steers())
    self.assertFalse(self.safety.get_controls_allowed())  # never ACC
    self.run_bus(5)
    self.assertTrue(self.steers())
    # Main on and off again ends it
    self.main = True
    self.run_bus()
    self.assertTrue(self.steers())
    self.main = False
    self.run_bus()
    self.assertFalse(self.steers())

  def test_lfa_while_braking(self):
    self.brake = True
    self.run_bus()
    self.press(LFA)
    self.assertTrue(self.steers())

  def test_brake_and_cruise_off_keep_steering(self):
    self.main = True
    self.run_bus()
    self.run_bus(0.1, SET)
    self.cruise = True
    self.run_bus()
    self.assertTrue(self.safety.get_controls_allowed())
    self.brake = True
    self.cruise = False
    self.run_bus()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.steers())

  def test_steering_blocked_during_dropout_and_back_after(self):
    self.main = True
    self.run_bus()
    self.drop = ("TCS13",)
    self.run_bus(2.5)
    self.assertFalse(self.steers())
    self.drop = ()
    self.run_bus(2.1)
    self.assertTrue(self.steers())

  def test_main_already_on_when_safety_starts(self):
    # SCC11 can arrive before the first tick sees the rest of the bus: must not latch off for the whole drive
    self.safety.init_tests()
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.PARAM)
    self.safety.set_alternative_experience(ALT_EXP_MADS)
    self.main = True
    self.t = 5_000_000
    self.safety.set_timer(self.t)
    self.msg("SCC11", MainMode_ACC=1)
    self.safety.safety_tick()
    self.assertFalse(self.steers())
    self.run_bus(2.1)
    self.assertTrue(self.steers())

  def test_relay_malfunction_is_final(self):
    self.main = True
    self.run_bus()
    self.safety.set_relay_malfunction(True)
    self.press(LFA)
    self.assertFalse(self.steers())

  def test_off_without_the_mads_flag(self):
    self.start(alt_exp=0)
    self.main = True
    self.run_bus()
    self.press(LFA)
    self.assertFalse(self.steers())


class TestMadsOpLong(MadsBase):
  PARAM = int(HyundaiSafetyFlags.LONG)

  def test_each_button_latches(self):
    for button in (LFA, MAIN, SET, RES):
      with self.subTest(button=button):
        self.start()
        self.assertFalse(self.steers())
        self.press(button)
        self.assertTrue(self.steers())
        self.assertEqual(button in (SET, RES), bool(self.safety.get_controls_allowed()))

  def test_cancel_keeps_steering(self):
    self.press(SET)
    self.press(CANCEL)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.steers())

  def test_acc_fault_drops_and_needs_a_press(self):
    self.press(LFA)
    self.acc_fault = True
    self.run_bus()
    self.assertFalse(self.steers())
    self.acc_fault = False
    self.run_bus()
    self.assertFalse(self.steers())
    self.press(LFA)
    self.assertTrue(self.steers())

  def test_held_button_does_not_relatch(self):
    self.run_bus(0.1, LFA)
    self.acc_fault = True
    self.run_bus(0.1, LFA)
    self.acc_fault = False
    self.run_bus(0.1, LFA)
    self.assertFalse(self.steers())


if __name__ == "__main__":
  unittest.main()
