import numpy as np
import pytest

from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan
from openpilot.selfdrive.controls.lib.longitudinal_planner import (
  CONTROL_N_T_IDX,
  LongitudinalPlanner,
)
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold


def make_planner(dt=0.05, fcw=False, held_stop=False):
  planner = LongitudinalPlanner.__new__(LongitudinalPlanner)
  planner.dt = dt
  planner.fcw = fcw
  planner._stop_hold = StopHold()
  planner._stop_hold.should_stop = held_stop
  planner._e2e_stop_frames = 0
  return planner


def test_edge_uses_lower_vego_stopping_threshold():
  empty_fp = {bus: {} for bus in range(8)}
  cp_edge = CarInterface.get_params(CAR.FORD_EDGE_MK2, empty_fp, [], False, False, True)
  cp_escape = CarInterface.get_params(CAR.FORD_ESCAPE_MK4, empty_fp, [], False, False, True)
  assert cp_edge.vEgoStopping == pytest.approx(0.25)
  assert cp_edge.vEgoStarting == pytest.approx(0.25)
  assert cp_escape.vEgoStopping == pytest.approx(0.50)


def test_get_accel_from_plan_respects_edge_vego_stopping():
  speeds_creep = np.full_like(CONTROL_N_T_IDX, 0.35)  # 1.26 km/h 蠕行
  accels_zero = np.zeros_like(CONTROL_N_T_IDX)
  _, should_stop_creep = get_accel_from_plan(speeds_creep, accels_zero, CONTROL_N_T_IDX,
                                             action_t=0.2, vEgoStopping=0.25)
  assert not should_stop_creep

  t_idxs = np.array(CONTROL_N_T_IDX)
  speeds_stop = np.maximum(0.0, 0.20 - 0.10 * t_idxs)  # 0.72 km/h 减速停稳
  accels_decel = np.full_like(t_idxs, -0.10)
  _, should_stop_near_zero = get_accel_from_plan(speeds_stop, accels_decel, CONTROL_N_T_IDX,
                                                 action_t=0.2, vEgoStopping=0.25)
  assert should_stop_near_zero


def test_e2e_should_stop_blocks_pullaway_and_single_frame_glitches():
  planner = make_planner()
  # 模型请求正加速度或实车正在起步加速时，拦截误闪
  for _ in range(6):
    assert not planner._filter_e2e_should_stop(True, 0.14, 0.10, False, True)
    assert not planner._filter_e2e_should_stop(True, 0.0, 0.79, False, True)

  # 减速接近停车需连续 4 帧 (0.20s) 确认；中间断 1 帧即重新计数
  assert not planner._filter_e2e_should_stop(True, -0.20, -0.50, False, True)
  assert not planner._filter_e2e_should_stop(True, -0.20, -0.50, False, True)
  assert not planner._filter_e2e_should_stop(True, -0.20, -0.50, False, True)
  assert not planner._filter_e2e_should_stop(False, -0.20, -0.50, False, True)
  assert not planner._filter_e2e_should_stop(True, -0.20, -0.50, False, True)
  assert not planner._filter_e2e_should_stop(True, -0.20, -0.50, False, True)
  assert not planner._filter_e2e_should_stop(True, -0.20, -0.50, False, True)
  assert planner._filter_e2e_should_stop(True, -0.20, -0.50, False, True)


def test_e2e_should_stop_keeps_standstill_hold_and_fcw_immediate():
  assert make_planner()._filter_e2e_should_stop(True, -0.05, 0.0, True, True)
  assert make_planner(held_stop=True)._filter_e2e_should_stop(True, 0.02, 0.0, False, True)
  assert make_planner(fcw=True)._filter_e2e_should_stop(True, 0.20, 0.80, False, True)

  # 未启用过滤时保持原样并清零计数
  p = make_planner()
  p._e2e_stop_frames = 3
  assert p._filter_e2e_should_stop(True, 0.20, 0.80, False, False)
  assert p._e2e_stop_frames == 0
