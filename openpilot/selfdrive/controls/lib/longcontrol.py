import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP_SP, active, long_control_state,
                             should_stop, brake_pressed, cruise_standstill):
  # Gas Interceptor
  cruise_standstill = cruise_standstill and not CP_SP.enableGasInterceptor

  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self._is_edge = CP.carFingerprint == 'FORD_EDGE_MK2'

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(self.CP_SP, active, self.long_control_state,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if output_accel > self.CP.stopAccel:
        # 锐界 8AT 怠速蠕行推力约 +0.35 m/s^2：切入 stopping 时立刻建立 -0.45 底限压住蠕行，防停稳前再往前窜
        init_cap = -0.45 if self._is_edge else 0.0
        output_accel = min(output_accel, init_cap)
        stopping_rate = 0.8 if self._is_edge else 1.0
        output_accel -= stopping_rate * DT_CTRL  # m/s^2/s while trying to stop
      self.reset()

    else:  # LongCtrlState.pid
      if self._is_edge and self.pid.i > 0.0 and (a_target < -0.05 or (CS.vEgo < 0.8 and a_target <= 0.05)):
        # 规划器明确减速或极低速临停时立刻泄放正向油门积分，消除 0.6~0.8s 减速延迟与临停前误松刹车前窜
        self.pid.i = 0.0
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target)
      if self._is_edge:
        if self.pid.i < -0.25:
          # 防止 ABS 液压建压延迟期间负向积分过度累积造成过刹与点头（前馈 a_target 仍 100% 直通）
          self.pid.i = -0.25
          output_accel = self.pid.f + self.pid.p + self.pid.i
        elif self.pid.i > 0.0 and (a_target < -0.05 or (CS.vEgo < 0.8 and a_target <= 0.05)):
          self.pid.i = 0.0
          output_accel = self.pid.f + self.pid.p + self.pid.i

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
