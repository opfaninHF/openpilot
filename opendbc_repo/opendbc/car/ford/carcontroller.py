import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, apply_hysteresis, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford import fordcan
from opendbc.car.ford.edge_tuning import get_edge_t_follow
import openpilot.cereal.messaging as messaging
from opendbc.car.ford.values import CarControllerParams, FordFlags, CAR
from opendbc.car.interfaces import CarControllerBase, V_CRUISE_MAX

LongCtrlState = structs.CarControl.Actuators.LongControlState
VisualAlert = structs.CarControl.HUDControl.VisualAlert

EDGE_GENTLE_ACCEL_PATH = '/data/params/edge_gentle_accel'
EDGE_GENTLE_ACCEL_MAX = 1.35      # m/s^2
EDGE_GENTLE_ACCEL_JERK_UP = 0.8   # m/s^3 (仅限制正加速度上升速率，不限制收油与刹车)
EDGE_GENTLE_POLL_FRAMES = 50      # 每 1 秒读取一次开关（ACC 50Hz）

def read_edge_gentle_accel_enabled() -> bool:
  try:
    with open(EDGE_GENTLE_ACCEL_PATH, 'r', encoding='utf-8') as f:
      return f.read().strip() != '0'
  except OSError:
    return True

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


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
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
    self._edge_gentle_accel_enabled = read_edge_gentle_accel_enabled() if self._is_edge else False
    self._edge_gas_last = 0.0
    self._edge_acc_step = 0
    self._edge_sm = messaging.SubMaster(['radarState']) if self._is_edge else None
    self._highway_coast_active = False
    self._highway_coast_closing = False
    self._low_speed_gentle_brake_active = False
    self._low_speed_zigzag_phase = _ZIGZAG_WAIT_DECEL
    self._low_speed_zigzag_accel_frames = 0

  def update(self, CC, CC_SP, CS, now_nanos):
    can_sends = []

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
    # send steer msg at 20Hz
    if (self.frame % CarControllerParams.STEER_STEP) == 0:
      # Bronco and some other cars consistently overshoot curv requests
      # Apply some deadzone + smoothing convergence to avoid oscillations
      if self.CP.carFingerprint in (CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_F_150_MK14):
        self.anti_overshoot_curvature_last = anti_overshoot(actuators.curvature, self.anti_overshoot_curvature_last, CS.out.vEgoRaw)
        apply_curvature = self.anti_overshoot_curvature_last
      else:
        apply_curvature = actuators.curvature

      # apply rate limits, curvature error limit, and clip to signal range
      current_curvature = -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)
      # No blending at low speed due to lack of torque wind-up and inaccurate current curvature
      if CS.out.vEgoRaw > 9:
        apply_curvature = float(np.clip(apply_curvature, current_curvature - CarControllerParams.CURVATURE_ERROR,
                                        current_curvature + CarControllerParams.CURVATURE_ERROR))
      apply_curvature = CarControllerParams.CURVATURE_LIMITS.apply_limits(apply_curvature, self.apply_curvature_last, CS.out.vEgoRaw,
                                                                          0., lat_active, CarControllerParams.STEER_STEP)
      self.apply_curvature_last = apply_curvature

      if self.CP.flags & FordFlags.CANFD:
        # TODO: extended mode
        # Ford uses four individual signals to dictate how to drive to the car. Curvature alone (limited to 0.02 m^-1)
        # can actuate the steering for a large portion of any lateral movements. However, in order to get further control on
        # steer actuation, the other three signals are necessary. Ford controls vehicles differently than most other makes.
        # A detailed explanation on ford control can be found here:
        # https://www.f150gen14.com/forum/threads/introducing-bluepilot-a-ford-specific-fork-for-comma3x-openpilot.24241/#post-457706
        mode = 1 if lat_active else 0
        counter = (self.frame // CarControllerParams.STEER_STEP) % 0x10
        can_sends.append(fordcan.create_lat_ctl2_msg(self.packer, self.CAN, mode, 0., 0., -self.apply_curvature_last, 0., counter))
      else:
        can_sends.append(fordcan.create_lat_ctl_msg(self.packer, self.CAN, lat_active, 0., 0., -self.apply_curvature_last, 0.))

    # send lka msg at 33Hz
    if (self.frame % CarControllerParams.LKA_STEP) == 0:
      can_sends.append(fordcan.create_lka_msg(self.packer, self.CAN))

    ### longitudinal control ###
    # send acc msg at 50Hz
    if self.CP.openpilotLongitudinalControl and (self.frame % CarControllerParams.ACC_CONTROL_STEP) == 0:
      raw_accel = actuators.accel
      accel = raw_accel
      gas = raw_accel

      if CC.longActive:
        # Compensate for engine creep at low speed.
        # Either the ABS does not account for engine creep, or the correction is very slow
        # TODO: verify this applies to EV/hybrid
        accel = apply_creep_compensation(accel, CS.out.vEgo)

        # The stock system has been seen rate limiting the brake accel to 5 m/s^3,
        # however even 3.5 m/s^3 causes some overshoot with a step response.
        accel = max(accel, self.accel - (3.5 * CarControllerParams.ACC_CONTROL_STEP * DT_CTRL))

      if self._is_edge:
        if self._edge_sm is not None:
          self._edge_sm.update(0)
        now_s = now_nanos * 1e-9
        lead_fresh = _lead_message_fresh(self._edge_sm, 'radarState', now_s)
        lead = self._edge_sm['radarState'].leadOne if lead_fresh else None
        pitch = float(CC.orientationNED[1]) if (len(CC.orientationNED) == 3 and math.isfinite(CC.orientationNED[1])) else 0.0

        if self._edge_acc_step % EDGE_GENTLE_POLL_FRAMES == 0:
          self._edge_gentle_accel_enabled = read_edge_gentle_accel_enabled()
        self._edge_acc_step += 1

        # 1. 低速舒适缓刹（使用 radarState.leadOne 统一雷达坐标，50Hz 精确 6.0s 窗口）
        lead_d = float(lead.dRel) if (lead is not None and lead.present) else None
        lead_vr = float(lead.vRel) if (lead is not None and lead.present) else None
        (self._low_speed_gentle_brake_active, self._low_speed_zigzag_phase,
         self._low_speed_zigzag_accel_frames, accel) = update_low_speed_gentle_brake(
          accel, raw_accel, self.accel, CS.out.vEgo, lead_d, lead_vr,
          self._low_speed_gentle_brake_active, self._low_speed_zigzag_phase,
          self._low_speed_zigzag_accel_frames, fcw_alert, CC.longActive, CS.out.standstill,
        )

        if not CC.longActive:
          # 未激活时跟随当前车体正加速度，避免接管瞬间突降再爬升
          self._edge_gas_last = float(np.clip(CS.out.aEgo, 0.0, EDGE_GENTLE_ACCEL_MAX))
          self._highway_coast_active = False
          self._highway_coast_closing = False
        else:
          # 2. 锐界温和加速（1.35 m/s^2 + 0.8 m/s^3 升油门斜率）
          if self._edge_gentle_accel_enabled:
            max_step_up = EDGE_GENTLE_ACCEL_JERK_UP * ACC_CONTROL_DT
            pos_cap = min(EDGE_GENTLE_ACCEL_MAX, max(0.0, self._edge_gas_last) + max_step_up)
            if gas > pos_cap:
              gas = pos_cap
            if accel > pos_cap:
              accel = pos_cap

          # 3. 高速智能滑行（独立于温和加速开关，带滞回与接管/上坡保护）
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

      accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      gas = float(np.clip(gas, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

      # PCM applies pitch compensation to gas/accel, but we need to compensate for the brake/pre-charge bits
      accel_due_to_pitch = 0.0
      if len(CC.orientationNED) == 3:
        accel_due_to_pitch = math.sin(CC.orientationNED[1]) * ACCELERATION_DUE_TO_GRAVITY

      accel_pitch_compensated = accel + accel_due_to_pitch
      if accel_pitch_compensated > 0.3 or not CC.longActive:
        self.brake_request = False
      elif accel_pitch_compensated < 0.0:
        self.brake_request = True

      stopping = CC.actuators.longControlState == LongCtrlState.stopping

      # Both gas and accel are in m/s^2, accel is used solely for braking.
      # 锐界开启温和加速时启用油刹互斥，避免带刹给油干吼。
      if not CC.longActive or gas < CarControllerParams.MIN_GAS or (
        self._is_edge and (self.brake_request or stopping)
      ):
        gas = CarControllerParams.INACTIVE_GAS

      if self._is_edge and CC.longActive:
        self._edge_gas_last = float(max(0.0, gas))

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
