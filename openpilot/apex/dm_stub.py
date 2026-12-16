"""Apex: benign 20 Hz driverMonitoringState stub.

dmonitoringmodeld only runs in Driver View (IsDriverViewEnabled) so the DM neural net
consumes zero compute onroad. This stub keeps selfdrived, controlsd, and UI fed with a
valid, never-alerting, never-locked-out driverMonitoringState packet.
"""
from __future__ import annotations

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper, config_realtime_process
from openpilot.selfdrive.monitoring.policy import DriverMonitoring


def dm_stub_thread() -> None:
  config_realtime_process([0, 1, 2, 3], 5)
  params = Params()
  # Clear any lingering lockout from an earlier stock build
  params.remove("DriverTooDistracted")

  pm = messaging.PubMaster(["driverMonitoringState"])
  dm = DriverMonitoring(rhd_saved=params.get_bool("IsRhdDetected"), always_on=False)
  dm.lockout_active = False
  dm.lockout_count = 0

  rk = Ratekeeper(20, print_delay_threshold=None)
  while True:
    dat = dm.get_state_packet(valid=True)
    state = dat.driverMonitoringState
    state.alertLevel = log.DriverMonitoringState.AlertLevel.none
    state.lockout = False
    state.alwaysOnLockout = False
    state.alwaysOn = False
    state.awarenessPercent = 100
    state.driverInteracting = True
    state.visionPolicyState.alwaysOnSleep.warning = False
    state.visionPolicyState.uncertainOffroadAlertPercent = 0
    pm.send("driverMonitoringState", dat)
    rk.keep_time()
