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
STOPPING_HOLD_LOCK_V_MS = 0.30
BRAKE_GAS_CUTOFF_ACCEL = -0.05

# 城区接近慢车/静止前车提前收油滑行（仅削减正油门至 0，绝不削弱任何刹车）
URBAN_COAST_MIN_V_MS = 6.0
URBAN_COAST_CLOSING_VREL = -1.2
URBAN_COAST_STOP_MARGIN_M = 6.0
URBAN_COAST_AREQ_START = 0.45
URBAN_COAST_AREQ_FULL = 0.75
URBAN_COAST_TTC_START = 5.0
URBAN_COAST_TTC_FULL = 3.8

# 锐界 ABS/ESP 预充压与主动建压独立控制（彻底清除 C3X +3.5° 虚假上坡偏置，参考 BluePilot bp-full）
EDGE_BRAKE_LOW_V_MS = 4.2             # <= 15 km/h 保持低门槛，消除低速憋大招与二次回弹
EDGE_BRAKE_HIGH_V_MS = 10.0           # >= 36 km/h 允许轻减速纯松油静音滑行
EDGE_PRECHARGE_ON_LOW = -0.05         # 低速预充压介入 (m/s^2)
EDGE_PRECHARGE_ON_HIGH = -0.14        # 中高速预充压介入 (m/s^2，轻贴刹车片消空行程)
EDGE_PRECHARGE_OFF_LOW = 0.02
EDGE_PRECHARGE_OFF_HIGH = -0.02
EDGE_BRAKE_ON_LOW = -0.08             # 低速主动建压介入 (m/s^2)
EDGE_BRAKE_ON_HIGH = -0.22            # 中高速主动建压介入 (m/s^2)
EDGE_BRAKE_OFF_LOW = 0.02             # 低速干净松开（绝不在 -0.4 时误松）
EDGE_BRAKE_OFF_HIGH = -0.04           # 中高速干净松开（消除 +0.30 拖尾嗡嗡声）
EDGE_BRAKE_URGENT_ACCEL = -1.2        # 强减速直通唤醒

# ABS 接通瞬间从零软斜坡建压（彻底消灭 0->1 冷启动 1.8x 液压过冲与嘎嘎响）
EDGE_ONSET_START_ACCEL = -0.15        # 非紧急接通首帧锚点 (m/s^2)
EDGE_ONSET_JERK_LOW_V = 1.3           # 低速建压斜率 (m/s^3)
EDGE_ONSET_JERK_HIGH_V = 1.8          # 中高速建压斜率 (m/s^3)

# 低速跟车防窜油门柔化（根治一窜一刹“坐摇摇车”）
EDGE_CRAWL_MAX_V_MS = 5.5             # < 20 km/h 低速跟车区间
EDGE_CRAWL_LEAD_DIST_M = 18.0
EDGE_CRAWL_CLOSE_DIST_M = 10.0
EDGE_CRAWL_CLOSE_LEAD_V_MS = 4.5
EDGE_CRAWL_CLOSE_GAS_CAP = 0.65       # 近距跟车正油门上限 (m/s^2)
EDGE_CRAWL_STOPGO_DIST_M = 8.0        # < 8m 拥堵走走停停起步防猛窜区间
EDGE_CRAWL_STOPGO_LEAD_V_MS = 3.0
EDGE_CRAWL_STOPGO_GAS_CAP = 0.50      # 拥堵挪步起步温和油门上限 (m/s^2)
EDGE_CRAWL_GAS_RISE_JERK = 0.8        # 低速正油门爬升斜率 (m/s^3)

# 极低速近距拥堵防点头制动收敛（锐界 <6 km/h 时 ABS 液压实测增益约 1.8~2.1x，限制命令值防冷咬过冲）
EDGE_CRAWL_BRAKE_FULL_V_MS = 1.4      # <= 5.0 km/h 全量生效
EDGE_CRAWL_BRAKE_FADE_V_MS = 1.8      # >= 6.5 km/h 平滑淡出至不限制
EDGE_CRAWL_BRAKE_MIN_DIST_M = 3.6     # <= 3.6m 无条件直通
EDGE_CRAWL_BRAKE_FULL_DIST_M = 4.6    # >= 4.6m 柔和封顶
EDGE_CRAWL_BRAKE_MAX_DIST_M = 8.0
EDGE_CRAWL_BRAKE_MIN_TTC_S = 2.5      # TTC <= 2.5s 无条件直通
EDGE_CRAWL_BRAKE_EMERGENCY_ACCEL = -1.2
EDGE_CRAWL_BRAKE_CMD_CAP = -0.58      # 实测对应车身约 -1.0 ~ -1.2 m/s^2 柔和停稳


def update_edge_brake_and_precharge(prev_brake: bool, prev_precharge: bool, accel: float,
                                    raw_accel: float, v_ego: float, long_active: bool,
                                    stopping_state: bool, standstill: bool,
                                    fcw: bool) -> tuple[bool, bool]:
  """Pitch-bias-free independent pre-charge & brake actuation for Edge MK2."""
  if not long_active:
    return False, False

  # 1. 驻车/刹停防溜保护：stopping 状态无条件保持刹车与预充压，彻底防止临停松刹前窜越线
  if stopping_state:
    return True, True
  if standstill:
    if accel < 0.0:
      return True, True
    if accel > 0.15:
      return False, False
    return prev_brake, (prev_precharge or prev_brake)

  # 2. 紧急/强减速直接双开
  if fcw or raw_accel <= EDGE_BRAKE_URGENT_ACCEL:
    if accel < 0.0:
      return True, True

  # 3. 常规行进间：随车速自适应预充压 + 主动建压（纯 accel，绝不叠加偏置坡度）
  prchg_on = float(np.interp(v_ego, [EDGE_BRAKE_LOW_V_MS, EDGE_BRAKE_HIGH_V_MS],
                             [EDGE_PRECHARGE_ON_LOW, EDGE_PRECHARGE_ON_HIGH]))
  prchg_off = float(np.interp(v_ego, [EDGE_BRAKE_LOW_V_MS, EDGE_BRAKE_HIGH_V_MS],
                              [EDGE_PRECHARGE_OFF_LOW, EDGE_PRECHARGE_OFF_HIGH]))
  brk_on = float(np.interp(v_ego, [EDGE_BRAKE_LOW_V_MS, EDGE_BRAKE_HIGH_V_MS],
                           [EDGE_BRAKE_ON_LOW, EDGE_BRAKE_ON_HIGH]))
  brk_off = float(np.interp(v_ego, [EDGE_BRAKE_LOW_V_MS, EDGE_BRAKE_HIGH_V_MS],
                            [EDGE_BRAKE_OFF_LOW, EDGE_BRAKE_OFF_HIGH]))

  brake = prev_brake
  if accel > brk_off:
    brake = False
  elif accel < brk_on:
    brake = True

  precharge = prev_precharge
  if accel > prchg_off:
    precharge = False
  elif accel < prchg_on:
    precharge = True

  precharge = precharge or brake
  return brake, precharge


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


def apply_edge_creep_compensation(accel: float, v_ego: float, standstill: bool = False, stopping: bool = False) -> float:
  # 行进间将蠕行补偿峰值控制在 0.30 消除低速点头；临停(stopping)/停稳驻车时给足 0.45~0.60 压死 8AT 怠速蠕行
  if standstill:
    creep_peak = 0.60
  elif stopping:
    creep_peak = float(np.interp(v_ego, [0.0, 0.5, 2.8], [0.60, 0.45, 0.0]))
  else:
    creep_peak = float(np.interp(v_ego, [0.3, 2.8], [0.30, 0.0]))
  creep_accel = float(np.interp(accel, [-0.35, 0.15], [creep_peak, 0.0]))
  return float(accel - creep_accel)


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


def apply_edge_crawl_brake_cap(accel: float, raw_accel: float, v_ego: float,
                               lead_distance: float | None, lead_v_rel: float | None,
                               fcw: bool, long_active: bool, standstill: bool,
                               stopping: bool) -> float:
  """Converge low-speed stop-and-go brake command (<6 km/h, 3.6~8m) to prevent 2x ABS hydraulic overshoot."""
  if (not long_active or standstill or stopping or fcw or
      accel >= EDGE_CRAWL_BRAKE_CMD_CAP or
      raw_accel <= EDGE_CRAWL_BRAKE_EMERGENCY_ACCEL or
      v_ego >= EDGE_CRAWL_BRAKE_FADE_V_MS):
    return accel
  if lead_distance is None or lead_v_rel is None or not (math.isfinite(lead_distance) and math.isfinite(lead_v_rel)):
    return accel
  if lead_distance <= EDGE_CRAWL_BRAKE_MIN_DIST_M or lead_distance >= EDGE_CRAWL_BRAKE_MAX_DIST_M:
    return accel
  closing_speed = max(0.0, -lead_v_rel)
  if closing_speed > 0.0 and (lead_distance / closing_speed) <= EDGE_CRAWL_BRAKE_MIN_TTC_S:
    return accel
  dist_cap = float(np.interp(
    lead_distance,
    [EDGE_CRAWL_BRAKE_MIN_DIST_M, EDGE_CRAWL_BRAKE_FULL_DIST_M],
    [EDGE_CRAWL_BRAKE_EMERGENCY_ACCEL, EDGE_CRAWL_BRAKE_CMD_CAP],
  ))
  cap = float(np.interp(
    v_ego,
    [EDGE_CRAWL_BRAKE_FULL_V_MS, EDGE_CRAWL_BRAKE_FADE_V_MS],
    [dist_cap, EDGE_CRAWL_BRAKE_EMERGENCY_ACCEL],
  ))
  return float(max(accel, cap))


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
    self.precharge_request = False
    self._brake_onset_ramp_active = False
    self.main_on_last = False
    self.lkas_enabled_last = False
    self.steer_alert_last = False
    self.lead_distance_bars_last = None
    self.distance_bar_frame = 0
    self._is_edge = CP.carFingerprint == CAR.FORD_EDGE_MK2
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
      lka_lat_active = lat_active and not (self.angle_human_turn_active or self.angle_stall_blip_active)
      shadow_curvature = -self.bp_kappa_cmd if lka_lat_active else 0.0
      can_sends.append(fordcan_ext.create_lka_msg(
        self.packer, self.CAN, lka_lat_active, hud_control, True, shadow_curvature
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
        is_stopping_now = CC.actuators.longControlState == LongCtrlState.stopping
        accel = apply_edge_creep_compensation(accel, CS.out.vEgo, CS.out.standstill, is_stopping_now) if self._is_edge else apply_creep_compensation(accel, CS.out.vEgo)

        # The stock system has been seen rate limiting the brake accel to 5 m/s^3,
        # however even 3.5 m/s^3 causes some overshoot with a step response.
        accel = max(accel, self.accel - (3.5 * CarControllerParams.ACC_CONTROL_STEP * DT_CTRL))
      else:
        accel = 0.0
        gas = CarControllerParams.INACTIVE_GAS

      if self._is_edge:
        now_s = now_nanos * 1e-9
        lead_fresh = _lead_message_fresh(self.sm, 'radarState', now_s)
        lead = self.sm['radarState'].leadOne if lead_fresh else None

        lead_d = float(lead.dRel) if (lead is not None and lead.present) else None
        lead_vr = float(lead.vRel) if (lead is not None and lead.present) else None

        # 0. 初段柔和建压（消除从巡航/给油切入减速时的突兀“咯噔”感，紧急制动及 stopping 驻停直通）
        if CC.actuators.longControlState != LongCtrlState.stopping:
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
            # 锐界 C3X pitch 有 +0.055 rad 静态零偏，高速巡航滑行传 0.0 避免误判常年爬坡
            gas, _, self._highway_coast_closing = highway_follow_gas(
              gas, CS.out.vEgo, lead, pitch=0.0, target_t_follow=get_edge_t_follow(),
              was_closing=self._highway_coast_closing,
            )
          else:
            self._highway_coast_closing = False
          if not (CS.out.gasPressed or CS.out.brakePressed):
            gas = urban_approach_coast_gas(gas, CS.out.vEgo, lead)
            # 低速跟车防窜油门柔化（消除一窜一刹坐摇摇车）
            if (CS.out.vEgo < EDGE_CRAWL_MAX_V_MS and lead is not None and lead.present and
                lead_d is not None and lead_d < EDGE_CRAWL_LEAD_DIST_M and gas > 0.0):
              if lead_d < EDGE_CRAWL_STOPGO_DIST_M and float(lead.vLead) < EDGE_CRAWL_STOPGO_LEAD_V_MS:
                gas = min(gas, EDGE_CRAWL_STOPGO_GAS_CAP)
              elif lead_d < EDGE_CRAWL_CLOSE_DIST_M and float(lead.vLead) < EDGE_CRAWL_CLOSE_LEAD_V_MS:
                gas = min(gas, EDGE_CRAWL_CLOSE_GAS_CAP)
              prev_pos_gas = max(self.gas, 0.0)
              gas = min(gas, prev_pos_gas + EDGE_CRAWL_GAS_RISE_JERK * ACC_CONTROL_DT)

        # 2.5 极低速近距走走停停制动收敛（抑制 <6 km/h ABS 2x 液压冷咬点头，紧急/近距/stopping 无条件直通）
        accel = apply_edge_crawl_brake_cap(
          accel, raw_accel, CS.out.vEgo, lead_d, lead_vr, fcw_alert, CC.longActive,
          CS.out.standstill, CC.actuators.longControlState == LongCtrlState.stopping,
        )

        # 3. stopping 阶段未完全停稳时柔和建压，同时保证至少达到 -0.60 压住 8AT 怠速蠕行防前窜
        if (CC.longActive and CC.actuators.longControlState == LongCtrlState.stopping and
            not CS.out.standstill and CS.out.vEgo > STOPPING_SOFT_MIN_V_MS and
            not fcw_alert and (lead_d is None or lead_d > STOPPING_SOFT_MIN_DIST_M)):
          if self.accel <= -0.55:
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
        prev_brk = self.brake_request
        self.brake_request, self.precharge_request = update_edge_brake_and_precharge(
          self.brake_request, self.precharge_request, accel, raw_accel,
          CS.out.vEgo, CC.longActive, stopping_state, CS.out.standstill, fcw_alert,
        )
        # ABS 接通瞬间从零软斜坡建压：消除 0->1 冷启动 1.8x 液压过冲与嘎嘎响
        urgent_onset = fcw_alert or CS.out.standstill or stopping_state or (raw_accel <= SOFT_BRAKE_ENTRY_EMERGENCY_ACCEL)
        if not self.brake_request or not CC.longActive or urgent_onset:
          self._brake_onset_ramp_active = False
        elif not prev_brk and self.brake_request:
          self._brake_onset_ramp_active = True
          if accel < EDGE_ONSET_START_ACCEL:
            accel = EDGE_ONSET_START_ACCEL
        elif self._brake_onset_ramp_active:
          onset_jerk = float(np.interp(
            CS.out.vEgo,
            [EDGE_BRAKE_LOW_V_MS, EDGE_BRAKE_HIGH_V_MS],
            [EDGE_ONSET_JERK_LOW_V, EDGE_ONSET_JERK_HIGH_V],
          ))
          ramped = max(accel, min(self.accel, 0.0) - onset_jerk * ACC_CONTROL_DT)
          if ramped <= accel + 1e-6:
            self._brake_onset_ramp_active = False
          else:
            accel = ramped
        # 严格油刹互斥（参考 BluePilot）：只要主动建压生效则彻底关油门
        if self.brake_request:
          gas = CarControllerParams.INACTIVE_GAS
      else:
        if accel_pitch_compensated > 0.3 or not CC.longActive:
          self.brake_request = False
        elif accel_pitch_compensated < 0.0:
          self.brake_request = True
        self.precharge_request = self.brake_request

      stopping = stopping_state
      if self._is_edge:
        stopping = stopping and (CS.out.standstill or CS.out.vEgo < STOPPING_HOLD_LOCK_V_MS)
      # TODO: look into using the actuators packet to send the desired speed
      can_sends.append(fordcan.create_acc_msg(
        self.packer, self.CAN, CC.longActive, gas, accel, stopping,
        self.brake_request, v_ego_kph=V_CRUISE_MAX,
        precharge_request=self.precharge_request,
      ))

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
