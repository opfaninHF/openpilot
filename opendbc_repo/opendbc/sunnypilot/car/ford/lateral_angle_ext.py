"""
BluePilot: Ford path-angle-primary lateral control (ported from 1112 for 3xl).
"""
import numpy as np
from numpy import clip, interp

from opendbc.car import DT_CTRL
from opendbc.car.ford.values import CAR, CarControllerParams
from opendbc.sunnypilot.car.ford.lateral_base_ext import LateralResult
from opendbc.sunnypilot.car.ford.human_turn import HumanTurnDetector
from opendbc.sunnypilot.car.ford.lane_center_trim import LaneCenterTrim
from openpilot.selfdrive.modeld.constants import ModelConstants

_GAIN_CAN = (1.00, 1.15)
_GAIN_CANFD_BOF = (0.95, 0.95)
_GAIN_CANFD_SUV = (1.00, 1.05)

_CANFD_BOF_CARS = frozenset({
  CAR.FORD_F_150_MK14,
  CAR.FORD_F_150_LIGHTNING_MK1,
  CAR.FORD_EXPEDITION_MK4,
  CAR.FORD_RANGER_MK2,
})
_CANFD_SUV_CARS = frozenset({
  CAR.FORD_MUSTANG_MACH_E_MK1,
  CAR.FORD_ESCAPE_MK4_5,
})

FORD_DBC_PATH_ANGLE_MIN = -0.5
FORD_DBC_PATH_ANGLE_MAX = 0.5235

_FORD_PATH_ANGLE_BLEND_RATIO_DEFAULT = 0.40
_DT_MDL = 0.05
_VLT_T_EXTRA_MAX = 0.07
_VLT_V_LOW_MS = 25.0 * 0.44704
_VLT_V_HIGH_MS = 55.0 * 0.44704
_VLT_KAPPA_FULL = 0.005
_VLT_KAPPA_TAPER = 0.020

_PSCM_SAT_UNWIND_RATE = 0.02
_STEER_DT = CarControllerParams.STEER_STEP * DT_CTRL
_ANGLE_KAPPA_DEVIATION = 0.005
_ANGLE_GAIN_HIGH_C_RATIO = 1.20
_STALL_HOLD_S = 0.5
_STALL_BLIP_FRAMES = 6
_STALL_COOLDOWN_S = 2.0
_STALL_MAX_BLIPS = 3
_PRESS_BLIP_MIN_S = 0.5
_BLIP_MAX_PATH_ANGLE = 0.10


class LateralAngleExt:
  def __init__(self, CP=None, CP_SP=None):
    if not hasattr(self, 'CP'):
      self.CP = CP
    self.path_angle_blend_ratio = _FORD_PATH_ANGLE_BLEND_RATIO_DEFAULT
    self.vlt_extra_max = _VLT_T_EXTRA_MAX
    self.path_angle_gain_lowC_highV = 1.0
    self.path_angle_gain_highC_highV = 1.0
    self.low_speed_curv_factor = 1.0
    self.high_speed_curv_factor = 1.0
    self.user_dampening_factor = 1.0
    self.angle_base_gain = 1.10
    self.angle_deviation_clip = _ANGLE_KAPPA_DEVIATION
    self.lane_center_trim = LaneCenterTrim()
    self.enable_lane_positioning_ang = False
    self.custom_path_offset_ang = 0.0
    self.lane_centering_strength_ang = 0.25
    self.blendful_enabled = False
    self.blendful_curvature = 0.0
    self.blendful_trust = 0.0
    self.lane_change_factor_high_ang = 1.0
    self.bp_kappa_cmd = 0.0
    self.bp_curvature_deviation_limited = False
    self._desired_curvature_last = 0.0
    self.human_turn_detector = HumanTurnDetector()
    self.angle_human_turn_active = False
    self.stall_blip_hold_s = 0.0
    self.stall_blip_frames_left = 0
    self.stall_blip_cooldown_s = 0.0
    self.stall_blip_count = 0
    self.angle_stall_blip_active = False
    self.press_timer_s = 0.0

  def blendful_delta(self, CS) -> float:
    if (self.blendful_enabled and self.blendful_trust > 0.05 and not self.lane_change and
        not (CS.out.leftBlinker or CS.out.rightBlinker)):
      return self.blendful_curvature
    return 0.0

  def update_angle_params(self, params):
    fp = getattr(self.CP, 'carFingerprint', '')
    if fp in _CANFD_BOF_CARS:
      low, high = _GAIN_CANFD_BOF
    elif fp in _CANFD_SUV_CARS:
      low, high = _GAIN_CANFD_SUV
    else:
      low, high = _GAIN_CAN
    self.path_angle_gain_lowC_highV = low
    self.path_angle_gain_highC_highV = high
    if params is not None and hasattr(params, "get_bool"):
      try:
        self.blendful_enabled = bool(params.get_bool("Blendful"))
      except Exception:
        pass

  def update_angle_strategy(self, CC, CS, actuators, CP, lat_active_override: bool | None = None):
    v_ego = float(CS.out.vEgoRaw)
    lat_active = bool(CC.latActive) if lat_active_override is None else bool(lat_active_override)

    curvature_rate = 0.0
    path_offset = 0.0
    path_angle = 0.0
    ramp_type = 0
    lateral_uncertainty = 0.0
    precision = 1

    if not lat_active:
      self.path_angle_last = 0.0
      self.apply_curvature_last = 0.0
      self.bp_curvature_deviation_limited = False
      self.bp_kappa_cmd = self.get_current_curvature(CS)
      self.human_turn_detector.reset()
      self.angle_human_turn_active = False
      self.lane_center_trim.reset()
      self._desired_curvature_last = float(actuators.curvature)
      self.stall_blip_hold_s = 0.0
      self.stall_blip_frames_left = 0
      self.stall_blip_cooldown_s = 0.0
      self.stall_blip_count = 0
      self.angle_stall_blip_active = False
      self.press_timer_s = 0.0
      self.precision_type = 1
      return LateralResult(0.0, 0.0, 0.0, 0.0, 0, 1, 0.0)

    self.angle_human_turn_active = self.human_turn_detector.update(
      True, CS.out.steeringPressed, CS.out.steeringAngleDeg)
    if self.angle_human_turn_active:
      self.path_angle_last = 0.0
      self.apply_curvature_last = 0.0
      self.bp_curvature_deviation_limited = False
      self.bp_kappa_cmd = self.get_current_curvature(CS)
      self._desired_curvature_last = float(actuators.curvature)
      self.lane_center_trim.reset()
      self.stall_blip_hold_s = 0.0
      self.stall_blip_frames_left = 0
      self.stall_blip_cooldown_s = 0.0
      self.stall_blip_count = 0
      self.angle_stall_blip_active = False
      self.press_timer_s = 0.0
      self.precision_type = 1
      return LateralResult(0.0, 0.0, 0.0, 0.0, 0, 1, 0.0)

    if CS.out.steeringPressed:
      self.press_timer_s += _STEER_DT
    else:
      if (self.press_timer_s >= _PRESS_BLIP_MIN_S and self.stall_blip_cooldown_s <= 0.0
          and self.stall_blip_frames_left <= 0
          and abs(self.path_angle_last) < _BLIP_MAX_PATH_ANGLE):
        self.stall_blip_frames_left = _STALL_BLIP_FRAMES
      self.press_timer_s = 0.0

    if self.stall_blip_frames_left > 0:
      self.stall_blip_frames_left -= 1
      self.angle_stall_blip_active = True
      self.path_angle_last = 0.0
      self.apply_curvature_last = 0.0
      self.bp_curvature_deviation_limited = False
      self.bp_kappa_cmd = self.get_current_curvature(CS)
      self._desired_curvature_last = float(actuators.curvature)
      self.lane_center_trim.reset()
      self.precision_type = 1
      if self.stall_blip_frames_left <= 0:
        self.stall_blip_cooldown_s = _STALL_COOLDOWN_S
      return LateralResult(0.0, 0.0, 0.0, 0.0, 0, 1, 0.0)
    self.angle_stall_blip_active = False

    self.precision_type = 1
    precision = 1
    desired_curvature = float(actuators.curvature)

    _t_base = float(clip(self.sm['lateralDelay'].lateralDelay, 0.1, 0.15)) + _DT_MDL
    _speed_factor = float(interp(v_ego, [_VLT_V_LOW_MS, _VLT_V_HIGH_MS], [1.0, 0.0]))
    _kappa_at_t_base = 0.0
    if self.model is not None and len(self.model.orientationRate.z) >= len(ModelConstants.T_IDXS):
      _curvatures_ref = np.array(self.model.orientationRate.z) / max(0.01, v_ego)
      _kappa_at_t_base = abs(float(interp(_t_base, ModelConstants.T_IDXS, _curvatures_ref)))
    _kappa_entering = _kappa_at_t_base > abs(desired_curvature)
    if _kappa_entering:
      _kappa_factor = 0.8
    else:
      _kappa_factor = float(interp(abs(desired_curvature), [_VLT_KAPPA_FULL, _VLT_KAPPA_TAPER], [1.0, 0.0]))
    curvature_lookup_time = _t_base + self.vlt_extra_max * _speed_factor * _kappa_factor

    predicted_curvature = 0.0
    if self.model is not None and len(self.model.orientationRate.z) >= len(ModelConstants.T_IDXS):
      curvatures = np.array(self.model.orientationRate.z) / max(0.01, v_ego)
      predicted_curvature = float(interp(curvature_lookup_time, ModelConstants.T_IDXS, curvatures))

    b = float(clip(self.path_angle_blend_ratio, 0.0, 1.0))
    b_speed_factor = float(interp(v_ego, [8.0, 22.0], [0.45, 1.0]))
    b_kappa_factor = float(interp(abs(desired_curvature), [0.001, 0.010], [1.0, 0.55]))
    b = float(clip(b * b_speed_factor * b_kappa_factor, 0.10, 0.60))

    _pscm_lim = getattr(CS, 'lat_ctl_lim_stat', 0)
    _dbc_sat = (self.path_angle_last >= FORD_DBC_PATH_ANGLE_MAX * 0.90 or
                self.path_angle_last <= FORD_DBC_PATH_ANGLE_MIN * 0.90)
    _in_hard_sat = _pscm_lim >= 2 or _dbc_sat
    _desired_falling = abs(desired_curvature) < abs(self._desired_curvature_last) - 0.010
    _on_exit_near_limit = not _kappa_entering and (_pscm_lim >= 1 or _in_hard_sat or _desired_falling)
    b_blend = float(clip(b * 0.25, 0.0, 1.0)) if _on_exit_near_limit else b
    requested_curvature = predicted_curvature * b_blend + desired_curvature * (1.0 - b_blend)
    self._desired_curvature_last = desired_curvature

    if self.model is not None:
      self.lane_change = self.model.meta.laneChangeState in (1, 2, 3)
    else:
      self.lane_change = False

    lane_change_factor = interp(
      v_ego, self.lane_change_factor_bp, [self.lane_change_factor_low, self.lane_change_factor_high_ang]
    )
    if self.lane_change and self.model is not None:
      if self.model.meta.laneChangeDirection == 1 and requested_curvature < 0:
        requested_curvature *= lane_change_factor
        precision = 0
      elif self.model.meta.laneChangeDirection == 2 and requested_curvature > 0:
        requested_curvature *= lane_change_factor
        precision = 0
    self.precision_type = precision

    kappa_cmd = float(requested_curvature)
    kappa_cmd = self.lane_center_trim.update(
      kappa_cmd, self.model, v_ego, self.enable_lane_positioning_ang,
      self.custom_path_offset_ang, self.lane_centering_strength_ang,
      lat_active, self.lane_change)
    # desired_curvature already includes (1 - b_blend) of blendful; add only b_blend so total is 1.0x
    kappa_cmd += self.blendful_delta(CS) * b_blend

    current_curvature = self.get_current_curvature(CS)
    self.bp_curvature_deviation_limited = False
    if v_ego > 9:
      _kappa_cmd_pre_error_clip = kappa_cmd
      kappa_cmd = float(clip(kappa_cmd, current_curvature - self.angle_deviation_clip,
                             current_curvature + self.angle_deviation_clip))
      self.bp_curvature_deviation_limited = bool(abs(kappa_cmd - _kappa_cmd_pre_error_clip) > 1e-9)

    self.low_gain_calc = interp(
      v_ego, [13.5, 26.82], [self.angle_base_gain, (self.path_angle_gain_lowC_highV * self.user_dampening_factor)]
    )
    self.high_gain_calc = interp(
      v_ego, [13.5, 26.82],
      [(self.angle_base_gain * _ANGLE_GAIN_HIGH_C_RATIO * self.low_speed_curv_factor),
       (self.path_angle_gain_highC_highV * self.high_speed_curv_factor)]
    )
    self.curvature_factor = interp(abs(kappa_cmd), [0.0007, 0.001], [self.low_gain_calc, self.high_gain_calc])

    path_angle = kappa_cmd * v_ego * self.curvature_factor

    if _in_hard_sat:
      _last = self.path_angle_last
      _last_mag = abs(_last)
      _curr_mag = abs(path_angle)
      if _curr_mag > _last_mag:
        path_angle = _last
      elif _last_mag - _curr_mag > _PSCM_SAT_UNWIND_RATE:
        _limited_mag = _last_mag - _PSCM_SAT_UNWIND_RATE
        path_angle = float(_limited_mag if _last >= 0 else -_limited_mag)
    elif _pscm_lim >= 1:
      path_angle = float(clip(path_angle, -abs(self.path_angle_last), abs(self.path_angle_last)))

    path_angle = min(FORD_DBC_PATH_ANGLE_MAX, max(FORD_DBC_PATH_ANGLE_MIN, path_angle))

    _soft_roc = float(interp(v_ego, [9., 10., 15., 25.], [0.055, 0.055, 0.0425, 0.009]))
    path_angle = float(clip(path_angle,
                            self.path_angle_last - _soft_roc,
                            self.path_angle_last + _soft_roc))

    path_offset = 0.0
    self.path_angle_last = path_angle
    self.apply_curvature_last = 0.0
    self.bp_kappa_cmd = self.get_current_curvature(CS) if CS.out.steeringPressed else kappa_cmd

    self.stall_blip_cooldown_s = max(0.0, self.stall_blip_cooldown_s - _STEER_DT)
    _stall_gap_min = 2.0 * self.angle_deviation_clip
    _stall_gap = desired_curvature - current_curvature
    _stalled = (not CS.out.steeringPressed and not self.lane_change and v_ego > 9.0
                and abs(_stall_gap) > _stall_gap_min
                and abs(desired_curvature) > abs(current_curvature))
    if _stalled:
      if self.bp_curvature_deviation_limited and self.stall_blip_cooldown_s <= 0.0:
        self.stall_blip_hold_s += _STEER_DT
      if (self.stall_blip_hold_s >= _STALL_HOLD_S and self.stall_blip_count < _STALL_MAX_BLIPS
          and abs(self.path_angle_last) < _BLIP_MAX_PATH_ANGLE):
        self.stall_blip_frames_left = _STALL_BLIP_FRAMES
        self.stall_blip_hold_s = 0.0
        self.stall_blip_count += 1
    else:
      self.stall_blip_hold_s = 0.0
      if CS.out.steeringPressed or abs(_stall_gap) < 0.5 * _stall_gap_min:
        self.stall_blip_count = 0

    ramp_type = 2
    return LateralResult(0.0, curvature_rate, path_offset, path_angle, ramp_type, precision, lateral_uncertainty)
