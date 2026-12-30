#!/usr/bin/env python3
import os
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper, config_realtime_process
from openpilot.selfdrive.monitoring.policy import DriverMonitoring


def _dmonitoringd_no_driver_loop():
  # C3XL has no cabin camera (DISABLE_DRIVER=1): emit a clean 20Hz valid heartbeat
  # so selfdrived's commIssue health checks remain active without DM nags/lockouts.
  pm = messaging.PubMaster(['driverMonitoringState'])
  rk = Ratekeeper(20, print_delay_threshold=None)
  while True:
    msg = messaging.new_message('driverMonitoringState', valid=True)
    dms = msg.driverMonitoringState
    dms.lockout = False
    dms.alwaysOnLockout = False
    dms.alertLevel = log.DriverMonitoringState.AlertLevel.none
    dms.activePolicy = log.DriverMonitoringState.MonitoringPolicy.vision
    dms.visionPolicyState.awarenessPercent = 100
    dms.visionPolicyState.faceDetected = True
    dms.visionPolicyState.isDistracted = False
    dms.visionPolicyState.uncertainOffroadAlertPercent = 0
    pm.send('driverMonitoringState', msg)
    rk.keep_time()


def dmonitoringd_thread():
  config_realtime_process([0, 1, 2, 3], 5)

  if os.getenv("DISABLE_DRIVER"):
    _dmonitoringd_no_driver_loop()
    return

  params = Params()
  pm = messaging.PubMaster(['driverMonitoringState'])
  sm = messaging.SubMaster(['driverStateV2', 'extrinsicsCalibration', 'carState', 'selfdriveState', 'modelV2',
                            'carControl'], poll='driverStateV2')

  DM = DriverMonitoring(rhd_saved=params.get_bool("IsRhdDetected"), always_on=params.get_bool("AlwaysOnDM"))
  demo_mode=False

  # 20Hz <- dmonitoringmodeld
  while True:
    sm.update()
    if not sm.updated['driverStateV2']:
      # iterate when model has new output
      continue

    valid = sm.all_checks()
    if demo_mode and sm.valid['driverStateV2']:
      DM.run_step(sm, demo=True)
    elif valid:
      DM.run_step(sm, demo=demo_mode)

    # publish
    dat = DM.get_state_packet(valid=valid)
    pm.send('driverMonitoringState', dat)

    # load live always-on toggle
    if sm['driverStateV2'].frameId % 40 == 1:
      DM.always_on = params.get_bool("AlwaysOnDM")
      demo_mode = params.get_bool("IsDriverViewEnabled")

    # save rhd virtual toggle every 5 mins
    if (sm['driverStateV2'].frameId % 6000 == 0 and not demo_mode and
     DM.wheelpos_offsetter.filtered_stat.n > DM.settings._WHEELPOS_FILTER_MIN_COUNT and
     DM.wheel_on_right == (DM.wheelpos_offsetter.filtered_stat.M > DM.settings._WHEELPOS_THRESHOLD)):
      params.put_bool("IsRhdDetected", DM.wheel_on_right)

def main():
  dmonitoringd_thread()


if __name__ == '__main__':
  main()
