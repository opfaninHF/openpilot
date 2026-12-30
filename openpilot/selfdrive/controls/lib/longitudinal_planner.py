#!/usr/bin/env python3
import numpy as np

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

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

# 锐界接近静止/慢车恒定匀减速引导（雷达+视觉双重确认，提前温柔线性减速，告别临近突刹）
EDGE_APPROACH_MIN_V_MS = 5.0          # >= 18 km/h 切入
EDGE_APPROACH_HOLD_MIN_V_MS = 3.0     # 已切入后平滑保持至 10.8 km/h，避免中途突松
EDGE_APPROACH_MIN_DIST_M = 10.0       # 切入最小距离 (m)
EDGE_APPROACH_HOLD_MIN_DIST_M = 6.0   # 已切入后平滑保持至 6.0m 再交接 MPC/E2E，消除 10m 台阶
EDGE_APPROACH_MAX_DIST_M = 85.0
EDGE_APPROACH_CLOSING_VREL = -1.5     # 明确拉近 (> 5.4 km/h 速差)
EDGE_APPROACH_HOLD_VREL = -0.6        # 已切入后的滞回退出相对速度阈值
EDGE_APPROACH_MIN_MODEL_PROB = 0.50   # 视觉同步确认本车道前车，防旁车道误触
EDGE_APPROACH_CONFIRM_FRAMES = 3      # 0.15s 连续确认
EDGE_APPROACH_START_DECEL = -0.45     # 物理匀减速度达到 -0.45 m/s^2 开始提前线性引导
EDGE_APPROACH_HOLD_DECEL = -0.35      # 已切入后的滞回维持阈值
EDGE_APPROACH_MAX_DECEL = -1.35       # 引导上限保持舒适匀速区间（更强减速交由 MPC/E2E）
EDGE_APPROACH_JERK = 0.65             # 极柔和切入斜率 (m/s^3)
EDGE_APPROACH_RELEASE_JERK = 1.20     # 双向平滑松刹斜率 (m/s^3)，防绿灯前车起步或近距交接时瞬间弹回

# 锐界低速视觉 shouldStop 防抖（移植自 1112：防单帧抖动误刹停）
EDGE_E2E_STOP_CONFIRM_S = 0.20
EDGE_E2E_STOP_MAX_ACCEL = 0.05
EDGE_E2E_STOP_MAX_A_EGO = 0.30

# 锐界静止前车过远（6~12m）防 E2E 提前刹停：双确认静止前车且非急刹时，允许温柔滑行至 6m 再交回稳停于 ~4.5-5.0m
EDGE_FAR_STOP_MIN_DIST_M = 6.0
EDGE_FAR_STOP_MAX_DIST_M = 12.0
EDGE_FAR_STOP_MAX_V_EGO_MS = 2.2      # < 7.9 km/h 临停蠕行段
EDGE_FAR_STOP_MAX_V_LEAD_MS = 0.8     # 确认前车静止/极慢
EDGE_FAR_STOP_MIN_MODEL_PROB = 0.60   # 雷达+视觉双确认，杜绝纯红灯停线误放行
EDGE_FAR_STOP_MIN_E2E_ACCEL = -0.85   # E2E 急刹/避险时绝不干预


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)
    self._is_edge = CP.carFingerprint == 'FORD_EDGE_MK2'
    self._edge_approach_frames = 0
    self._edge_approach_active = False
    self._edge_approach_accel = 0.0
    self._edge_e2e_stop_frames = 0

  def _filter_edge_e2e_should_stop(self, e2e_should_stop: bool, e2e_accel: float,
                                   a_ego: float, v_ego: float, standstill: bool, enabled: bool) -> bool:
    if not enabled:
      self._edge_e2e_stop_frames = 0
      return bool(e2e_should_stop)
    if not e2e_should_stop:
      self._edge_e2e_stop_frames = 0
      return False
    confirm_frames = max(1, round(EDGE_E2E_STOP_CONFIRM_S / self.dt))
    # 紧急、已停稳、或车速已低于 3.6 km/h 且未在起步加速时 0 延迟立刻锁入 stopping，杜绝临停前再点油门越线
    if self.fcw or standstill or self.output_should_stop or (v_ego < 1.0 and a_ego <= 0.15):
      self._edge_e2e_stop_frames = confirm_frames
      return True
    if e2e_accel > EDGE_E2E_STOP_MAX_ACCEL or a_ego > EDGE_E2E_STOP_MAX_A_EGO:
      self._edge_e2e_stop_frames = 0
      return False
    self._edge_e2e_stop_frames = min(self._edge_e2e_stop_frames + 1, confirm_frames)
    return self._edge_e2e_stop_frames >= confirm_frames

  def _edge_far_stationary_lead_crawl(self, v_ego: float, standstill: bool, lead,
                                      a_mpc: float, a_e2e: float, e2e_stop: bool,
                                      hard_brake_pred: bool, reset_state: bool) -> tuple[float, bool]:
    if (reset_state or not self._is_edge or not self.CP.openpilotLongitudinalControl or
        self.fcw or standstill or self.output_should_stop or hard_brake_pred or
        v_ego >= EDGE_FAR_STOP_MAX_V_EGO_MS or a_e2e < EDGE_FAR_STOP_MIN_E2E_ACCEL):
      return a_e2e, e2e_stop
    if not (lead is not None and lead.present and lead.radar and
            np.isfinite(lead.dRel) and np.isfinite(lead.vLead) and
            float(lead.modelProb) >= EDGE_FAR_STOP_MIN_MODEL_PROB and
            EDGE_FAR_STOP_MIN_DIST_M <= float(lead.dRel) <= EDGE_FAR_STOP_MAX_DIST_M and
            float(lead.vLead) < EDGE_FAR_STOP_MAX_V_LEAD_MS):
      return a_e2e, e2e_stop
    # 距离 8m->6m 线性收束目标滑行速度 1.35->0.90 m/s (4.9->3.2 km/h)，绝不压过 MPC 自身制动
    v_crawl = float(np.interp(float(lead.dRel), [EDGE_FAR_STOP_MIN_DIST_M, 8.0], [0.90, 1.35]))
    a_crawl = float(np.clip((v_crawl - v_ego) * 0.45, -0.35, 0.15))
    a_e2e_lifted = max(a_e2e, min(a_mpc, a_crawl))
    return a_e2e_lifted, False

  def _edge_constant_decel_approach(self, v_ego: float, lead, cur_a_target: float, reset_state: bool) -> float:
    if reset_state or not self._is_edge or not self.CP.openpilotLongitudinalControl:
      self._edge_approach_frames = 0
      self._edge_approach_active = False
      self._edge_approach_accel = cur_a_target
      return cur_a_target

    min_v = EDGE_APPROACH_HOLD_MIN_V_MS if self._edge_approach_active else EDGE_APPROACH_MIN_V_MS
    min_d = EDGE_APPROACH_HOLD_MIN_DIST_M if self._edge_approach_active else EDGE_APPROACH_MIN_DIST_M
    max_vrel = EDGE_APPROACH_HOLD_VREL if self._edge_approach_active else EDGE_APPROACH_CLOSING_VREL
    start_a = EDGE_APPROACH_HOLD_DECEL if self._edge_approach_active else EDGE_APPROACH_START_DECEL

    valid_lead = (
      lead is not None and lead.present and lead.radar and
      np.isfinite(lead.dRel) and np.isfinite(lead.vRel) and np.isfinite(lead.vLead) and
      float(lead.modelProb) >= EDGE_APPROACH_MIN_MODEL_PROB and
      v_ego >= min_v and
      min_d <= float(lead.dRel) <= EDGE_APPROACH_MAX_DIST_M and
      float(lead.vRel) < max_vrel
    )

    a_const = 0.0
    if valid_lead:
      d_target = 4.8 + 0.55 * max(float(lead.vLead), 0.0)
      room = max(float(lead.dRel) - d_target, 2.0)
      closing = max(0.0, -float(lead.vRel))
      a_const = -(closing * closing) / (2.0 * room)

    if not valid_lead or a_const > start_a:
      self._edge_approach_frames = 0
      if self._edge_approach_active:
        # 双向平滑释放：按 1.2 m/s^3 温柔回归 cur_a_target，绝不单帧松刹前窜
        released = self._edge_approach_accel + EDGE_APPROACH_RELEASE_JERK * self.dt
        if released >= cur_a_target:
          self._edge_approach_active = False
          self._edge_approach_accel = cur_a_target
          return cur_a_target
        self._edge_approach_accel = released
        return min(cur_a_target, released)
      self._edge_approach_accel = cur_a_target
      return cur_a_target

    if not self._edge_approach_active:
      self._edge_approach_frames = min(self._edge_approach_frames + 1, EDGE_APPROACH_CONFIRM_FRAMES)
      if self._edge_approach_frames < EDGE_APPROACH_CONFIRM_FRAMES:
        self._edge_approach_accel = cur_a_target
        return cur_a_target
      self._edge_approach_active = True
      self._edge_approach_accel = cur_a_target

    desired_const = float(np.clip(a_const, EDGE_APPROACH_MAX_DECEL, start_a))
    # 双向斜率平滑跟踪：加深 0.65 m/s^3，放松 1.20 m/s^3；更强刹车仍由 min(cur_a_target, ...) 零延迟直通
    prev_a = self._edge_approach_accel
    shaped = float(np.clip(
      desired_const,
      prev_a - EDGE_APPROACH_JERK * self.dt,
      prev_a + EDGE_APPROACH_RELEASE_JERK * self.dt,
    ))
    self._edge_approach_accel = shaped
    return min(cur_a_target, shaped)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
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

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality, v_ego=v_ego if self._is_edge else None)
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

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    output_a_target_e2e, output_should_stop_e2e = self._edge_far_stationary_lead_crawl(
      v_ego, sm['carState'].standstill, sm['radarState'].leadOne,
      output_a_target_mpc, output_a_target_e2e, output_should_stop_e2e,
      sm['modelV2'].meta.hardBrakePredicted, reset_state,
    )

    e2e_should_stop = self._filter_edge_e2e_should_stop(
      output_should_stop_e2e, output_a_target_e2e, sm['carState'].aEgo,
      v_ego, sm['carState'].standstill, self._is_edge and not reset_state,
    )
    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, e2e_should_stop)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    if self._is_edge:
      shaped_a = self._edge_constant_decel_approach(v_ego, sm['radarState'].leadOne, output_a_target, reset_state)
      if shaped_a < output_a_target:
        output_a_target = shaped_a
        self.mpc.source = LongitudinalPlanSource.lead0
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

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

    self.publish_longitudinal_plan_sp(sm, pm)
