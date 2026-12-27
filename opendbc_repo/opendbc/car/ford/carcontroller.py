import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, apply_hysteresis, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford import fordcan
from opendbc.car.ford.edge_tuning import get_edge_t_follow
from opendbc.car.ford.values import CarControllerParams, FordFlags, CAR
from opendbc.sunnypilot.car.ford.lateral_base_ext import LateralBaseExt
from opendbc.sunnypilot.car.ford.lateral_angle_ext import LateralAngleExt
from opendbc.sunnypilot.car.ford import fordcan_ext
from openpilot.common.params import Params
import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import CarControllerBase, V_CRUISE_MAX

LongCtrlState = structs.CarControl.Actuators.LongControlState
VisualAlert = structs.CarControl.HUDControl.VisualAlert

# 高速智能滑行（来自 1112 / BP8，带滞回、上坡及驾驶员接管保护）
ACC_CONTROL_DT = CarControllerParams.ACC_CONTROL_STEP * DT_CTRL
RADAR_LEAD_MAX_AGE_S = 0.25
LEAD_CLOCK_SKEW_S = 0.05
HIGHWAY_COAST_ENTER_V = 50.0 * CV.MPH_TO_MS
HIGHWAY_COAST_EXIT_V = 45.0 * CV.MPH_TO_MS
HIGHWAY_COAST_MIN_LEAD_V = 40.0 * CV.MPH_TO_MS
HIGHWAY_COAST_UPHILL_PITCH_RAD = 0.02
HIGHWAY_COAST_CLOSING_ENTER_VREL = -0.15
HIGHWAY_COAST_CLOSING_EXIT_VREL = -0.03
HIGHWAY_COAST_CLOSING_GAP_MARGIN_S = 0.15
HIGHWAY_COAST_PACING_GAP_MARGIN_S = 0.35
HIGHWAY_COAST_PACING_GAP_MARGIN_M = 8.0

# 低速之字形舒适缓刹（50Hz 精确 6.0 秒窗口，直接读 radarState.leadOne 统一雷达坐标）
LOW_SPEED_GENTLE_BRAKE_V_MS = 15.0 * CV.KPH_TO_MS
LOW_SPEED_GENTLE_BRAKE_DIST_M = 2.0
LOW_SPEED_GENTLE_BRAKE_EMERGENCY_ACCEL = -2.5
LOW_SPEED_GENTLE_BRAKE_JERK = 2.0
LOW_SPEED_GENTLE_BRAKE_TTC_S = 3.0
LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_MAX_S = 6.0
LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_THRESHOLD = 0.05
LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_MAX_FRAMES = round(LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_MAX_S / ACC_CONTROL_DT)
_ZIGZAG_WAIT_DECEL = 0
_ZIGZAG_WAIT_ACCEL = 1
_ZIGZAG_IN_ACCEL = 2

# 锐界初段柔和建压（抹平刚切入减速时的突兀“咯噔”感，紧急场景无条件直通）
SOFT_BRAKE_ENTRY_UPPER_ACCEL = -0.1
SOFT_BRAKE_ENTRY_LOWER_ACCEL = -0.9
SOFT_BRAKE_ENTRY_MIN_JERK = 1.3
SOFT_BRAKE_ENTRY_MAX_JERK = 3.5
SOFT_BRAKE_ENTRY_EMERGENCY_ACCEL = -2.5
SOFT_BRAKE_ENTRY_MIN_DIST_M = 2.8
SOFT_BRAKE_ENTRY_MIN_TTC_S = 2.5
STOPPING_SOFT_JERK = 0.8
STOPPING_SOFT_MIN_V_MS = 0.08
STOPPING_SOFT_MIN_DIST_M = 2.5
STOPPING_HOLD_LOCK_V_MS = 0.15
BRAKE_GAS_CUTOFF_ACCEL = -0.05

# 城区接近慢车/静止前车提前收油滑行（仅削减正油门至 0，绝不削弱任何刹车）
URBAN_COAST_MIN_V_MS = 6.0
URBAN_COAST_CLOSING_VREL = -1.2
URBAN_COAST_STOP_MARGIN_M = 6.0
URBAN_COAST_AREQ_START = 0.45
URBAN_COAST_AREQ_FULL = 0.75
URBAN_COAST_TTC_START = 5.0
URBAN_COAST_TTC_FULL = 3.8

# 锐界 ABS/ESP 液压泵随速静音滑行死区与滞回退出（紧急/低速/驻车无条件兜底）
EDGE_BRAKE_ENTER_LOW_V_MS = 4.0       # <= 14.4 km/h 保持高灵敏（应对 8AT 怠速蠕行）
EDGE_BRAKE_ENTER_HIGH_V_MS = 10.0     # >= 36.0 km/h 充分允许松油静音滑行
EDGE_BRAKE_ENTER_LOW_ACCEL = -0.05    # 低速唤醒门槛 (m/s^2)
EDGE_BRAKE_ENTER_HIGH_ACCEL = -0.30   # 中高速唤醒门槛 (m/s^2)
EDGE_BRAKE_EXIT_ACCEL = 0.08          # 常规退出滞回门槛 (m/s^2，原版 0.30 过宽导致持续嗡嗡拖尾)
EDGE_BRAKE_HOLD_EXIT_ACCEL = 0.30     # stopping/standstill 上坡驻车防溜退出门槛
EDGE_BRAKE_URGENT_DIST_M = 8.0        # 近距离前车立刻唤醒阈值 (m)
EDGE_BRAKE_URGENT_TTC_S = 3.0         # 快速逼近 TTC 立刻唤醒阈值 (s)
EDGE_BRAKE_URGENT_ACCEL = -0.8        # 中强减速请求立刻唤醒阈值 (m/s^2)


def update_edge_brake_request(prev_brake_request: bool, accel: float, accel_pitch_comp: float,
                              raw_accel: float, v_ego: float, long_active: bool,
                              stopping_state: bool, standstill: bool, fcw: bool,
                              lead_d: float | None, lead_vr: float | None) -> bool:
  if not long_active:
    return False

  # 1. 紧急/近距/刹停/驻车安全兜底：无条件使用 0.0 门槛立刻唤醒 ABS
  urgent = stopping_state or standstill or fcw or (raw_accel <= EDGE_BRAKE_URGENT_ACCEL)
  if not urgent and lead_d is not None and math.isfinite(lead_d):
    if lead_d <= EDGE_BRAKE_URGENT_DIST_M:
      urgent = True
    elif lead_vr is not None and math.isfinite(lead_vr) and lead_vr < 0.0:
      if (lead_d / (-lead_vr)) <= EDGE_BRAKE_URGENT_TTC_S:
        urgent = True

  # 2. 驻车/刹停状态防溜保护：只要实际请求负加速度且未达到明确起步阈值，绝不释放 ABS
  if stopping_state or standstill:
    if accel < 0.0:
      return True
    if accel_pitch_comp > EDGE_BRAKE_HOLD_EXIT_ACCEL:
      return False
    return prev_brake_request

  # 3. 常规行进间：收紧退出滞回 + 随车速自适应唤醒门槛
  if accel_pitch_comp > EDGE_BRAKE_EXIT_ACCEL:
    return False

  if urgent:
    enter_thresh = 0.0
  else:
    enter_thresh = float(np.interp(
      v_ego,
      [EDGE_BRAKE_ENTER_LOW_V_MS, EDGE_BRAKE_ENTER_HIGH_V_MS],
      [EDGE_BRAKE_ENTER_LOW_ACCEL, EDGE_BRAKE_ENTER_HIGH_ACCEL],
    ))

  if accel_pitch_comp < enter_thresh:
    return True
  return prev_brake_request


def _lead_message_fresh(sm, service: str, now_s: float, max_age_s: float = RADAR_LEAD_MAX_AGE_S) -> bool:
  if sm is None or not sm.valid[service]:
    return False
  stamp = sm.logMonoTime[service] * 1e-9
  return stamp > 0.0 and -LEAD_CLOCK_SKEW_S <= (now_s - stamp) <= max_age_s


def highway_follow_gas(gas: float, v_ego: float, lead, *,
                       pitch: float = 0.0, target_t_follow: float = 1.40,
                       was_closing: bool = False) -> tuple[float, str, bool]:
  if gas <= 0.0 or lead is None or not (lead.present and lead.radar):
    return gas, 'off', False
  if not all(math.isfinite(v) for v in (lead.dRel, lead.vRel, lead.vLead, pitch, target_t_follow, v_ego)):
    return gas, 'off', False
  if lead.dRel <= 0.0 or lead.vLead <= HIGHWAY_COAST_MIN_LEAD_V:
    return gas, 'off', False
  closing_dist = max(1.0, target_t_follow + HIGHWAY_COAST_CLOSING_GAP_MARGIN_S) * v_ego
  if (lead.vRel < HIGHWAY_COAST_CLOSING_ENTER_VREL and lead.dRel < closing_dist) or (
      was_closing and lead.vRel < HIGHWAY_COAST_CLOSING_EXIT_VREL and lead.dRel < closing_dist + 4.0):
    return 0.0, 'closing', True
  pacing_dist = (target_t_follow + HIGHWAY_COAST_PACING_GAP_MARGIN_S) * v_ego + HIGHWAY_COAST_PACING_GAP_MARGIN_M
  if pitch <= HIGHWAY_COAST_UPHILL_PITCH_RAD and abs(lead.vRel) <= 0.1 and lead.dRel <= pacing_dist and gas > 0.2:
    return 0.2, 'pacing', False
  return gas, 'off', False


def update_low_speed_gentle_brake(accel: float, requested_accel: float, previous_accel: float, v_ego: float,
                                  lead_distance: float | None, lead_v_rel: float | None,
                                  active: bool, zigzag_phase: int, accel_frames: int,
                                  fcw: bool, long_active: bool,
                                  standstill: bool) -> tuple[bool, int, int, float]:
  if lead_distance is None or lead_v_rel is None or not (math.isfinite(lead_distance) and math.isfinite(lead_v_rel)):
    return False, _ZIGZAG_WAIT_DECEL, 0, accel
  closing_speed = max(0.0, -lead_v_rel)
  ttc = lead_distance / closing_speed if closing_speed > 0.0 else float('inf')
  urgent = (
    not long_active or standstill or
    lead_distance <= LOW_SPEED_GENTLE_BRAKE_DIST_M or
    ttc <= LOW_SPEED_GENTLE_BRAKE_TTC_S or fcw or
    requested_accel <= LOW_SPEED_GENTLE_BRAKE_EMERGENCY_ACCEL
  )
  if urgent:
    return False, _ZIGZAG_WAIT_DECEL, 0, accel
  if not active:
    if zigzag_phase == _ZIGZAG_WAIT_DECEL:
      if requested_accel < -LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_THRESHOLD:
        zigzag_phase = _ZIGZAG_WAIT_ACCEL
    elif zigzag_phase == _ZIGZAG_WAIT_ACCEL:
      if requested_accel > LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_THRESHOLD:
        if v_ego < LOW_SPEED_GENTLE_BRAKE_V_MS:
          zigzag_phase = _ZIGZAG_IN_ACCEL
          accel_frames = 1
        else:
          zigzag_phase = _ZIGZAG_WAIT_DECEL
    elif zigzag_phase == _ZIGZAG_IN_ACCEL:
      if requested_accel < -LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_THRESHOLD:
        if accel_frames < LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_MAX_FRAMES:
          active = True
          zigzag_phase = _ZIGZAG_WAIT_DECEL
        else:
          zigzag_phase = _ZIGZAG_WAIT_ACCEL
        accel_frames = 0
      elif requested_accel > LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_THRESHOLD:
        if v_ego >= LOW_SPEED_GENTLE_BRAKE_V_MS:
          zigzag_phase = _ZIGZAG_WAIT_DECEL
          accel_frames = 0
        else:
          accel_frames += 1
          if accel_frames >= LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_MAX_FRAMES:
            zigzag_phase = _ZIGZAG_WAIT_DECEL
            accel_frames = 0
      else:
        zigzag_phase = _ZIGZAG_WAIT_DECEL
        accel_frames = 0
  if active:
    target_accel = accel
    max_decel_step = LOW_SPEED_GENTLE_BRAKE_JERK * ACC_CONTROL_DT
    accel = max(accel, previous_accel - max_decel_step)
    if accel == target_accel:
      active = False
  return active, zigzag_phase, accel_frames, accel


def anti_overshoot(apply_curvature, apply_curvature_last, v_ego):
  diff = 0.1
  tau = 5  # 5s smooths over the overshoot
  dt = DT_CTRL * CarControllerParams.STEER_STEP
  alpha = 1 - np.exp(-dt / tau)

  lataccel = apply_curvature * (v_ego ** 2)
  last_lataccel = apply_curvature_last * (v_ego ** 2)
  last_lataccel = apply_hysteresis(lataccel, last_lataccel, diff)
  last_lataccel = alpha * lataccel + (1 - alpha) * last_lataccel

  output_curvature = last_lataccel / (max(v_ego, 1) ** 2)

  return float(np.interp(v_ego, [5, 10], [apply_curvature, output_curvature]))


def apply_creep_compensation(accel: float, v_ego: float) -> float:
  creep_accel = np.interp(v_ego, [1., 3.], [0.6, 0.])
  creep_accel = np.interp(accel, [0., 0.2], [creep_accel, 0.])
  accel -= creep_accel
  return float(accel)


def apply_edge_creep_compensation(accel: float, v_ego: float) -> float:
  creep_accel = np.interp(v_ego, [1., 3.], [0.6, 0.])
  creep_accel = np.interp(accel, [-0.35, 0.25], [creep_accel, 0.])
  accel -= creep_accel
  return float(accel)


def apply_edge_soft_brake_entry(accel: float, raw_accel: float, previous_accel: float,
                                lead_distance: float | None, lead_v_rel: float | None,
                                fcw: bool, long_active: bool, standstill: bool) -> float:
  if not long_active or standstill or fcw or raw_accel <= SOFT_BRAKE_ENTRY_EMERGENCY_ACCEL:
    return accel
  if not (math.isfinite(accel) and math.isfinite(previous_accel)):
    return accel
  if accel >= previous_accel or previous_accel <= SOFT_BRAKE_ENTRY_LOWER_ACCEL:
    return accel
  if lead_distance is not None and lead_v_rel is not None and math.isfinite(lead_distance) and math.isfinite(lead_v_rel):
    if lead_distance <= SOFT_BRAKE_ENTRY_MIN_DIST_M:
      return accel
    closing_speed = max(0.0, -lead_v_rel)
    if closing_speed > 0.0 and (lead_distance / closing_speed) <= SOFT_BRAKE_ENTRY_MIN_TTC_S:
      return accel
  jerk = float(np.interp(
    previous_accel,
    [SOFT_BRAKE_ENTRY_LOWER_ACCEL, SOFT_BRAKE_ENTRY_UPPER_ACCEL],
    [SOFT_BRAKE_ENTRY_MAX_JERK, SOFT_BRAKE_ENTRY_MIN_JERK],
  ))
  return float(max(accel, previous_accel - jerk * ACC_CONTROL_DT))


def urban_approach_coast_gas(gas: float, v_ego: float, lead) -> float:
  if gas <= 0.0 or v_ego < URBAN_COAST_MIN_V_MS or lead is None or not lead.present:
    return gas
  if not all(math.isfinite(v) for v in (lead.dRel, lead.vRel, lead.vLead, v_ego)):
    return gas
  if lead.dRel <= 0.0 or lead.vRel >= URBAN_COAST_CLOSING_VREL or lead.vLead >= v_ego - 1.5:
    return gas
  closing_v = -lead.vRel
  ttc = lead.dRel / closing_v
  a_req = (closing_v * closing_v) / (2.0 * max(lead.dRel - URBAN_COAST_STOP_MARGIN_M, 1.0))
  if a_req < URBAN_COAST_AREQ_START and ttc > URBAN_COAST_TTC_START:
    return gas
  scale_a = float(np.interp(a_req, [URBAN_COAST_AREQ_START, URBAN_COAST_AREQ_FULL], [1.0, 0.0]))
  scale_t = float(np.interp(ttc, [URBAN_COAST_TTC_FULL, URBAN_COAST_TTC_START], [0.0, 1.0]))
  scale = min(scale_a, scale_t)
  return float(max(0.0, min(gas, gas * scale)))


PARAMS_UPDATE_FRAMES = 100


class CarController(CarControllerBase, LateralBaseExt, LateralAngleExt):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    LateralBaseExt.__init__(self, CP, CP_SP)
    LateralAngleExt.__init__(self, CP, CP_SP)
    self.params = Params()
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.CAN = fordcan.CanBus(CP)

    self.apply_curvature_last = 0
    self.anti_overshoot_curvature_last = 0
    self.accel = 0.0
    self.gas = 0.0
    self.brake_request = False
    self.main_on_last = False
    self.lkas_enabled_last = False
    self.steer_alert_last = False
    self.lead_distance_bars_last = None
    self.distance_bar_frame = 0
    self._is_edge = CP.carFingerprint == CAR.FORD_EDGE_MK2
    self._edge_sm = messaging.SubMaster(['radarState']) if self._is_edge else None
    self._highway_coast_active = False
    self._highway_coast_closing = False
    self._low_speed_gentle_brake_active = False
    self._low_speed_zigzag_phase = _ZIGZAG_WAIT_DECEL
    self._low_speed_zigzag_accel_frames = 0

  def update(self, CC, CC_SP, CS, now_nanos):
    can_sends = []

    LateralBaseExt.update_sm(self)
    if (self.frame % PARAMS_UPDATE_FRAMES) == 0:
      LateralAngleExt.update_angle_params(self, self.params)

    actuators = CC.actuators
    hud_control = CC.hudControl

    lat_active = CC.latActive
    if self.CP.flags & FordFlags.ALT_STEER_ANGLE and CS.out.steeringPressed:
      # The Edge MK2 angle interface can keep holding a steering angle after the driver takes over.
      # Release lateral control while driver torque is present so the EPS can recenter naturally.
      lat_active = False

    main_on = CS.out.cruiseState.available
    steer_alert = hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
    fcw_alert = hud_control.visualAlert == VisualAlert.fcw

    ### acc buttons ###
    if CC.cruiseControl.cancel:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, cancel=True))
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, cancel=True))
    elif CC.cruiseControl.resume and (self.frame % CarControllerParams.BUTTONS_STEP) == 0:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, resume=True))
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, resume=True))
    # if stock lane centering isn't off, send a button press to toggle it off
    # the stock system checks for steering pressed, and eventually disengages cruise control
    elif CS.acc_tja_status_stock_values["Tja_D_Stat"] != 0 and (self.frame % CarControllerParams.ACC_UI_STEP) == 0:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, tja_toggle=True))

    ### lateral control ###
    # send steer msg at 20Hz (compute lateral first, then emit LKA shadow before LMC on shared frames)
    lat_msg = None
    if (self.frame % CarControllerParams.STEER_STEP) == 0:
      # 1112 / BluePilot 4-signal angle-primary lateral control, preserving Edge MK2 driver-takeover release
      lat = LateralAngleExt.update_angle_strategy(self, CC, CS, actuators, self.CP, lat_active_override=lat_active)
      self.apply_curvature_last = lat.apply_curvature
      self.lateralUncertainty = lat.lateralUncertainty

      tx_lat_active = lat_active and not (self.angle_human_turn_active or self.angle_stall_blip_active)
      if self.CP.flags & FordFlags.CANFD:
        mode = 1 if tx_lat_active else 0
        counter = (self.frame // CarControllerParams.STEER_STEP) % 0x10
        lat_msg = fordcan_ext.create_lat_ctl2_msg(
          self.packer, self.CAN, mode, lat.ramp_type, lat.precision_type,
          -lat.path_offset, -lat.path_angle, -lat.apply_curvature, -lat.curvature_rate, counter
        )
      else:
        lat_msg = fordcan_ext.create_lat_ctl_msg(
          self.packer, self.CAN, tx_lat_active, lat.ramp_type, lat.precision_type,
          -lat.path_offset, -lat.path_angle, -lat.apply_curvature, -lat.curvature_rate
        )

    # send lka msg at 33Hz (before LMC on shared frames so ford.h shadow_curvature is synchronous)
    if (self.frame % CarControllerParams.LKA_STEP) == 0:
      shadow_curvature = -self.bp_kappa_cmd if lat_active else 0.0
      can_sends.append(fordcan_ext.create_lka_msg(
        self.packer, self.CAN, lat_active, hud_control, True, shadow_curvature
      ))
    if lat_msg is not None:
      can_sends.append(lat_msg)

    ### longitudinal control ###
    # send acc msg at 50Hz
    if self.CP.openpilotLongitudinalControl and (self.frame % CarControllerParams.ACC_CONTROL_STEP) == 0:
      raw_accel = actuators.accel
      accel = raw_accel
      gas = raw_accel
      lead_d = None
      lead_vr = None

      if CC.longActive:
        # Compensate for engine creep at low speed.
        # Either the ABS does not account for engine creep, or the correction is very slow
        # TODO: verify this applies to EV/hybrid
        accel = apply_edge_creep_compensation(accel, CS.out.vEgo) if self._is_edge else apply_creep_compensation(accel, CS.out.vEgo)

        # The stock system has been seen rate limiting the brake accel to 5 m/s^3,
        # however even 3.5 m/s^3 causes some overshoot with a step response.
        accel = max(accel, self.accel - (3.5 * CarControllerParams.ACC_CONTROL_STEP * DT_CTRL))
      else:
        accel = 0.0
        gas = CarControllerParams.INACTIVE_GAS

      if self._is_edge:
        if self._edge_sm is not None:
          self._edge_sm.update(0)
        now_s = now_nanos * 1e-9
        lead_fresh = _lead_message_fresh(self._edge_sm, 'radarState', now_s)
        lead = self._edge_sm['radarState'].leadOne if lead_fresh else None
        pitch = float(CC.orientationNED[1]) if (len(CC.orientationNED) == 3 and math.isfinite(CC.orientationNED[1])) else 0.0

        lead_d = float(lead.dRel) if (lead is not None and lead.present) else None
        lead_vr = float(lead.vRel) if (lead is not None and lead.present) else None

        # 0. 初段柔和建压（消除从巡航/给油切入减速时的突兀“咯噔”感，紧急制动直通）
        accel = apply_edge_soft_brake_entry(
          accel, raw_accel, self.accel, lead_d, lead_vr,
          fcw_alert, CC.longActive, CS.out.standstill,
        )

        # 1. 低速舒适缓刹（使用 radarState.leadOne 统一雷达坐标，50Hz 精确 6.0s 窗口）
        (self._low_speed_gentle_brake_active, self._low_speed_zigzag_phase,
         self._low_speed_zigzag_accel_frames, accel) = update_low_speed_gentle_brake(
          accel, raw_accel, self.accel, CS.out.vEgo, lead_d, lead_vr,
          self._low_speed_gentle_brake_active, self._low_speed_zigzag_phase,
          self._low_speed_zigzag_accel_frames, fcw_alert, CC.longActive, CS.out.standstill,
        )

        # 2. 高速智能滑行 + 城区接近慢车/静止前车提前收油（带滞回、上坡与接管保护）
        if not CC.longActive:
          self._highway_coast_active = False
          self._highway_coast_closing = False
        else:
          if CS.out.vEgo >= HIGHWAY_COAST_ENTER_V:
            self._highway_coast_active = True
          elif CS.out.vEgo < HIGHWAY_COAST_EXIT_V:
            self._highway_coast_active = False
          if self._highway_coast_active and not (CS.out.gasPressed or CS.out.brakePressed):
            gas, _, self._highway_coast_closing = highway_follow_gas(
              gas, CS.out.vEgo, lead, pitch=pitch, target_t_follow=get_edge_t_follow(),
              was_closing=self._highway_coast_closing,
            )
          else:
            self._highway_coast_closing = False
          if not (CS.out.gasPressed or CS.out.brakePressed):
            gas = urban_approach_coast_gas(gas, CS.out.vEgo, lead)

        # 3. stopping 阶段未完全停稳时柔和建压（避免 1km/h 刹停瞬间刹车暴涨 4 倍）
        if (CC.longActive and CC.actuators.longControlState == LongCtrlState.stopping and
            not CS.out.standstill and CS.out.vEgo > STOPPING_SOFT_MIN_V_MS and
            not fcw_alert and (lead_d is None or lead_d > STOPPING_SOFT_MIN_DIST_M)):
          accel = max(accel, self.accel - STOPPING_SOFT_JERK * ACC_CONTROL_DT)

        # 4. 明确减速时提前彻底松油（消除 gas 过 -0.5 门限时的阶跃顿挫与油刹拉扯）
        if CC.longActive and raw_accel < BRAKE_GAS_CUTOFF_ACCEL:
          gas = CarControllerParams.INACTIVE_GAS

      accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      gas = float(np.clip(gas, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

      # Both gas and accel are in m/s^2, accel is used solely for braking
      if not CC.longActive or gas < CarControllerParams.MIN_GAS:
        gas = CarControllerParams.INACTIVE_GAS

      # PCM applies pitch compensation to gas/accel, but we need to compensate for the brake/pre-charge bits
      accel_due_to_pitch = 0.0
      if len(CC.orientationNED) == 3 and math.isfinite(CC.orientationNED[1]):
        accel_due_to_pitch = math.sin(CC.orientationNED[1]) * ACCELERATION_DUE_TO_GRAVITY

      accel_pitch_compensated = accel + accel_due_to_pitch
      stopping_state = CC.actuators.longControlState == LongCtrlState.stopping
      if self._is_edge:
        self.brake_request = update_edge_brake_request(
          self.brake_request, accel, accel_pitch_compensated, raw_accel,
          CS.out.vEgo, CC.longActive, stopping_state, CS.out.standstill,
          fcw_alert, lead_d, lead_vr,
        )
      else:
        if accel_pitch_compensated > 0.3 or not CC.longActive:
          self.brake_request = False
        elif accel_pitch_compensated < 0.0:
          self.brake_request = True

      stopping = stopping_state
      if self._is_edge:
        stopping = stopping and (CS.out.standstill or CS.out.vEgo < STOPPING_HOLD_LOCK_V_MS)
      # TODO: look into using the actuators packet to send the desired speed
      can_sends.append(fordcan.create_acc_msg(self.packer, self.CAN, CC.longActive, gas, accel, stopping, self.brake_request, v_ego_kph=V_CRUISE_MAX))

      self.accel = accel
      self.gas = gas

    ### ui ###
    send_ui = (self.main_on_last != main_on) or (self.lkas_enabled_last != lat_active) or (self.steer_alert_last != steer_alert)
    # send lkas ui msg at 1Hz or if ui state changes
    if (self.frame % CarControllerParams.LKAS_UI_STEP) == 0 or send_ui:
      can_sends.append(fordcan.create_lkas_ui_msg(self.packer, self.CAN, main_on, lat_active, steer_alert, hud_control, CS.lkas_status_stock_values))

    # send acc ui msg at 5Hz or if ui state changes
    if hud_control.leadDistanceBars != self.lead_distance_bars_last:
      send_ui = True
      self.distance_bar_frame = self.frame

    if (self.frame % CarControllerParams.ACC_UI_STEP) == 0 or send_ui:
      show_distance_bars = self.frame - self.distance_bar_frame < 400
      can_sends.append(fordcan.create_acc_ui_msg(self.packer, self.CAN, self.CP, main_on, lat_active,
                                                 fcw_alert, CS.out.cruiseState.standstill, show_distance_bars,
                                                 hud_control, CS.acc_tja_status_stock_values))

    self.main_on_last = main_on
    self.lkas_enabled_last = lat_active
    self.steer_alert_last = steer_alert
    self.lead_distance_bars_last = hud_control.leadDistanceBars

    new_actuators = actuators.as_builder()
    new_actuators.curvature = self.apply_curvature_last
    new_actuators.accel = self.accel
    new_actuators.gas = self.gas

    self.frame += 1
    return new_actuators, can_sends
