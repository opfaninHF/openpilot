from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car.ford.carcontroller import (
  FUSION_STOCK_GO_DEBOUNCE_CYCLES,
  LOW_SPEED_GENTLE_BRAKE_JERK,
  LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_MAX_FRAMES,
  RADAR_LEAD_MAX_AGE_S,
  VISION_LEAD_MAX_AGE_S,
  CarController,
  LateralAngleExt,
  LateralBaseExt,
  LongCtrlState,
  _ZIGZAG_IN_ACCEL,
  _ZIGZAG_WAIT_ACCEL,
  _ZIGZAG_WAIT_DECEL,
  _lead_message_fresh,
  highway_follow_gas,
  update_low_speed_gentle_brake,
)
from opendbc.car import DT_CTRL, Bus, structs
from opendbc.car.ford import carcontroller
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import CAR, DBC, CarControllerParams, FordFlags
from opendbc.sunnypilot.car.ford import fordcan_ext
from opendbc.sunnypilot.car.ford.lateral_angle_ext import PATH_ANGLE_LIMIT


def test_low_speed_decel_accel_decel_under_six_seconds_is_rate_limited():
  active, phase, duration, accel = update_low_speed_gentle_brake(
    accel=-0.2, requested_accel=-0.2, previous_accel=0.0, v_ego=5.0,
    lead_distance=10.0, lead_v_rel=0.0, active=False, zigzag_phase=_ZIGZAG_WAIT_DECEL,
    accel_frames=0, fcw=False, long_active=True, standstill=False,
  )
  assert not active
  assert phase == _ZIGZAG_WAIT_ACCEL

  active, phase, duration, accel = update_low_speed_gentle_brake(
    accel=0.2, requested_accel=0.2, previous_accel=-0.2, v_ego=3.0,
    lead_distance=10.0, lead_v_rel=0.0, active=active, zigzag_phase=phase,
    accel_frames=duration, fcw=False, long_active=True, standstill=False,
  )
  assert phase == _ZIGZAG_IN_ACCEL
  assert duration == 1

  active, phase, duration, accel = update_low_speed_gentle_brake(
    accel=0.2, requested_accel=0.2, previous_accel=0.2, v_ego=3.0,
    lead_distance=10.0, lead_v_rel=0.0, active=active, zigzag_phase=phase,
    accel_frames=duration, fcw=False, long_active=True, standstill=False,
  )

  active, phase, duration, accel = update_low_speed_gentle_brake(
    accel=-0.5, requested_accel=-0.5, previous_accel=0.2, v_ego=3.0,
    lead_distance=10.0, lead_v_rel=0.0, active=active, zigzag_phase=phase,
    accel_frames=duration, fcw=False, long_active=True, standstill=False,
  )
  assert active
  assert accel == 0.2 - LOW_SPEED_GENTLE_BRAKE_JERK * CarControllerParams.ACC_CONTROL_STEP * DT_CTRL

  active, phase, duration, accel = update_low_speed_gentle_brake(
    accel=-0.5, requested_accel=-0.5, previous_accel=accel, v_ego=4.3,
    lead_distance=10.0, lead_v_rel=0.0, active=active, zigzag_phase=phase,
    accel_frames=duration, fcw=False, long_active=True, standstill=False,
  )
  assert active
  assert accel > -0.5


def test_low_speed_zigzag_does_not_trigger_when_accel_phase_reaches_six_seconds():
  active, phase, duration, accel = update_low_speed_gentle_brake(
    accel=-0.5, requested_accel=-0.5, previous_accel=0.2, v_ego=3.0,
    lead_distance=10.0, lead_v_rel=0.0, active=False, zigzag_phase=_ZIGZAG_IN_ACCEL,
    accel_frames=LOW_SPEED_GENTLE_BRAKE_ZIGZAG_ACCEL_MAX_FRAMES,
    fcw=False, long_active=True, standstill=False,
  )
  assert not active
  assert phase == _ZIGZAG_WAIT_ACCEL
  assert accel == -0.5


def test_low_speed_zigzag_candidate_resets_at_fifteen_kph():
  active, phase, duration, accel = update_low_speed_gentle_brake(
    accel=0.2, requested_accel=0.2, previous_accel=0.2, v_ego=15.0 / 3.6,
    lead_distance=10.0, lead_v_rel=0.0, active=False, zigzag_phase=_ZIGZAG_IN_ACCEL,
    accel_frames=50, fcw=False, long_active=True, standstill=False,
  )
  assert not active
  assert phase == _ZIGZAG_WAIT_DECEL
  assert duration == 0


def test_low_speed_gentle_brake_bypasses_at_two_meters():
  active, phase, duration, accel = update_low_speed_gentle_brake(
    accel=-0.5, requested_accel=-0.5, previous_accel=0.2, v_ego=3.0,
    lead_distance=2.0, lead_v_rel=0.0, active=True, zigzag_phase=_ZIGZAG_WAIT_DECEL,
    accel_frames=0, fcw=False, long_active=True, standstill=False,
  )
  assert not active
  assert accel == -0.5


def test_low_speed_gentle_brake_bypasses_for_ttc_fcw_and_hard_braking():
  risk_cases = [
    (10.0, -4.0, False, -0.5, -0.5),
    (10.0, 0.0, True, -0.5, -0.5),
    (10.0, 0.0, False, -2.5, -2.5),
  ]
  for lead_distance, lead_v_rel, fcw, accel, requested_accel in risk_cases:
    active, phase, duration, accel = update_low_speed_gentle_brake(
      accel=accel, requested_accel=requested_accel, previous_accel=0.2, v_ego=3.0,
      lead_distance=lead_distance, lead_v_rel=lead_v_rel, active=True, zigzag_phase=_ZIGZAG_WAIT_DECEL,
      accel_frames=0, fcw=fcw, long_active=True, standstill=False,
    )
    assert not active
    assert accel == requested_accel


@pytest.mark.parametrize(("seconds", "limited"), [(5.98, True), (6.0, False), (8.0, False)])
def test_low_speed_zigzag_uses_accdata_cadence(seconds, limited):
  active, phase, frames, accel = False, _ZIGZAG_WAIT_ACCEL, 0, 0.2
  for _ in range(round(seconds / (CarControllerParams.ACC_CONTROL_STEP * DT_CTRL))):
    active, phase, frames, accel = update_low_speed_gentle_brake(
      0.2, 0.2, accel, 3.0, 10.0, 0.0, active, phase, frames, False, True, False,
    )
  active, _, _, _ = update_low_speed_gentle_brake(
    -0.5, -0.5, accel, 3.0, 10.0, 0.0, active, phase, frames, False, True, False,
  )
  assert active == limited


@pytest.fixture
def edge_acc(monkeypatch):
  class SubMaster(dict):
    valid = {"radarState": True, "modelV2": True}
    logMonoTime = {"radarState": 1_000_000_000, "modelV2": 1_000_000_000}

  radar = structs.RadarData.new_message()
  lead = SimpleNamespace(status=True, radar=True, dRel=40., vRel=0., vLead=27., yRel=0.,
                         radarTrackId=1, aLeadK=0., aLeadTau=1.5, modelProb=0.9)
  sm = SubMaster(radarState=SimpleNamespace(leadOne=lead, radarErrors=radar.errors),
                 modelV2=SimpleNamespace(leadsV3=[]))
  monkeypatch.setattr(LateralBaseExt, "__init__", lambda self, *args: setattr(self, "sm", sm))
  monkeypatch.setattr(LateralBaseExt, "update_sm", lambda self: None)
  monkeypatch.setattr(LateralAngleExt, "__init__", lambda self, *args: None)
  monkeypatch.setattr(carcontroller, "Params", lambda: object())
  cp = SimpleNamespace(carFingerprint=CAR.FORD_EDGE_MK2, openpilotLongitudinalControl=True, safetyConfigs=[None])
  controller = CarController(DBC[CAR.FORD_EDGE_MK2], cp, None)
  controller._params = object()
  controller.lead_distance_bars_last = 0
  cc = structs.CarControl.new_message(longActive=True)
  cc.actuators.longControlState = LongCtrlState.pid
  cs = SimpleNamespace(out=structs.CarState.new_message(vEgo=27.),
                       acc_tja_status_stock_values={"Tja_D_Stat": 0}, buttons_stock_values={})
  parser = CANParser(DBC[CAR.FORD_EDGE_MK2][Bus.pt], [("ACCDATA", 50)], controller.CAN.main)

  def run(accel, now=1_000_000_000):
    controller.frame = 2  # exercise ACCDATA without the unrelated steering/UI frames
    cc.actuators.accel = accel
    _, msgs = controller.update(cc.as_reader(), None, cs, now)
    parser.update([now, msgs])
    return parser.vl["ACCDATA"]

  return controller, cc, cs, lead, run


def test_highway_coast_respects_lead_freshness_and_driver_override(edge_acc):
  controller, cc, cs, lead, run = edge_acc
  controller.ss = SimpleNamespace(personality=2)  # steady -> 1.25s
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(0.2)
  # 上坡 (>0.02 rad) 或远车不做 0.2 限幅
  cc.orientationNED = [0., 0.05, 0.]
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(1.)
  cc.orientationNED = [0., 0.0, 0.]
  lead.dRel = 90.
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(1.)
  lead.dRel = 35.
  # closing 进入门槛与滞回
  lead.vRel = -0.2
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(0.)
  lead.vRel = -0.05
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(0.)
  lead.vRel = 0.0
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(0.2)
  # 激进档 (0.75s) 对应更近的 closing 距离门槛
  controller.ss = SimpleNamespace(personality=0)
  lead.vRel = -0.2
  lead.dRel = 35.
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(1.)
  lead.dRel = 20.
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(0.)
  # 踩油门、消息过期、降速退出
  cs.out.gasPressed = True
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(1.)
  cs.out.gasPressed = False
  assert run(1.4, now=1_250_000_000)["AccPrpl_A_Rq"] == pytest.approx(1.)
  cs.out.vEgo = 19.
  assert run(1.4)["AccPrpl_A_Rq"] == pytest.approx(1.)


def test_lead_message_fresh_clock_skew_and_timeouts(edge_acc):
  controller, _, _, _, _ = edge_acc
  sm = controller.sm
  assert _lead_message_fresh(sm, "radarState", 0.98, RADAR_LEAD_MAX_AGE_S)
  assert _lead_message_fresh(sm, "radarState", 1.19, RADAR_LEAD_MAX_AGE_S)
  assert not _lead_message_fresh(sm, "radarState", 1.21, RADAR_LEAD_MAX_AGE_S)
  assert _lead_message_fresh(sm, "modelV2", 1.28, VISION_LEAD_MAX_AGE_S)
  assert not _lead_message_fresh(sm, "modelV2", 1.32, VISION_LEAD_MAX_AGE_S)


def test_no_lead_keeps_braking_and_avoids_hysteresis_gas_lockout(edge_acc):
  controller, cc, cs, lead, run = edge_acc
  lead.status = False
  for _ in range(30):
    braking = run(-1.)
  assert braking["AccBrkTot_A_Rq"] == pytest.approx(-1., abs=0.003)
  assert braking["AccBrkDecel_B_Rq"] == 1
  # 轻刹后平路发出 0.15 m/s^2 正向请求：即便 brake_request 仍处 +0.3 滞回区，也不应锁死油门
  cs.out.vEgo = 5.
  cc.orientationNED = [0., 0., 0.]
  gentle_resume = run(0.15)
  assert controller.brake_request
  assert gentle_resume["AccPrpl_A_Rq"] == pytest.approx(0.15)
  # 陡下坡净负请求或 stopping 时仍必须撤销油门
  cs.out.vEgo = 1.
  cc.orientationNED = [0., -0.10, 0.]
  hold = run(0.4)
  assert hold["AccBrkDecel_B_Rq"] == 1
  assert hold["AccPrpl_A_Rq"] == CarControllerParams.INACTIVE_GAS
  cc.orientationNED = [0., 0., 0.]
  cc.actuators.longControlState = LongCtrlState.stopping
  stopped = run(0.4)
  assert stopped["AccStopStat_B_Rq"] == 1
  assert stopped["AccPrpl_A_Rq"] == CarControllerParams.INACTIVE_GAS


def test_low_speed_creep_and_mild_decel_keep_continuous_gas(edge_acc):
  _, cc, cs, lead, run = edge_acc
  lead.status = False
  cc.orientationNED = [0., 0., 0.]
  for v_ego in (1.0, 1.1):
    cs.out.vEgo = v_ego
    for op_a in (0.17, 0.15, 0.02, -0.05, -0.35):
      msg = run(op_a)
      assert msg["AccPrpl_A_Rq"] == pytest.approx(op_a, abs=0.02)
      assert msg["AccPrpl_A_Rq"] > CarControllerParams.INACTIVE_GAS + 1.0

  cs.out.vEgo = 7.0
  mild_decel = run(-0.30)
  assert mild_decel["AccPrpl_A_Rq"] == pytest.approx(-0.30, abs=0.02)
  strong_decel = run(-0.60)
  assert strong_decel["AccPrpl_A_Rq"] == CarControllerParams.INACTIVE_GAS


def test_traffic_mode_low_speed_gentle_accel_and_off_invariance(edge_acc):
  controller, cc, cs, lead, run = edge_acc
  lead.status = False
  cc.orientationNED = [0., 0., 0.]
  controller._edge_gentle_accel_enabled = True

  # 未开启交通模式时，温和加速保持 1.0 m/s² 完全不变
  controller.ss = SimpleNamespace(trafficMode=False)
  cs.out.vEgo = 3.0
  assert run(1.6)["AccPrpl_A_Rq"] == pytest.approx(1.0, abs=0.02)

  # 开启交通模式时，<=30 km/h 放宽至 1.35，30~40 km/h 平滑过渡，>=40 km/h 恢复 1.0
  controller.ss = SimpleNamespace(trafficMode=True)
  cs.out.vEgo = 3.0
  assert run(1.6)["AccPrpl_A_Rq"] == pytest.approx(1.35, abs=0.02)
  cs.out.vEgo = 35.0 / 3.6
  assert run(1.6)["AccPrpl_A_Rq"] == pytest.approx(1.175, abs=0.02)
  cs.out.vEgo = 45.0 / 3.6
  assert run(1.6)["AccPrpl_A_Rq"] == pytest.approx(1.0, abs=0.02)

  # 关闭温和加速时不受影响
  controller._edge_gentle_accel_enabled = False
  cs.out.vEgo = 3.0
  assert run(1.6)["AccPrpl_A_Rq"] == pytest.approx(1.6, abs=0.02)


def test_stock_pullaway_waits_for_planner_stop_release(edge_acc):
  controller, cc, cs, _, run = edge_acc
  controller._fusion_enabled = controller._stock_acc_session = True
  cs.out.vEgo = 0.
  cs.out.standstill = cs.out.cruiseState.standstill = cs.out.cruiseState.enabled = True
  cs.out.cruiseState.speed = 20.
  cs.stock_acc_v_trg = 10.
  cs.stock_acc_enbl = True
  cs.stock_acc_prpl_pred = 0.4
  cc.actuators.longControlState = LongCtrlState.stopping
  for _ in range(20):
    held = run(-1.)
  assert held["AccStopStat_B_Rq"] == 1
  assert held["AccPrpl_A_Rq"] == CarControllerParams.INACTIVE_GAS
  cc.cruiseControl.resume = True
  for _ in range(FUSION_STOCK_GO_DEBOUNCE_CYCLES - 1):
    assert run(-1.)["AccStopStat_B_Rq"] == 1
  resumed = run(-1.)
  assert resumed["AccStopStat_B_Rq"] == 0
  assert resumed["AccPrpl_A_Rq"] > 0


def test_vision_fallback_uses_radar_coordinates(edge_acc):
  controller, _, _, _, _ = edge_acc
  controller.sm["modelV2"].leadsV3 = [SimpleNamespace(x=[3.2], v=[2.], a=[0.], prob=0.9)]
  d_rel, v_rel, source = controller._get_filtered_lead_state(3., None, 1.)
  assert d_rel == pytest.approx(1.68)
  assert v_rel == -1.
  assert source == "vision"
  assert controller._get_filtered_lead_state(3., None, 1.35) == (None, None, "none")


@pytest.mark.parametrize(("flags", "msg_name", "builder"), [
  (FordFlags.ALT_STEER_ANGLE, "LateralMotionControl",
   lambda packer, can, angle: fordcan_ext.create_lat_ctl_msg(packer, can, True, 2, 1, 0.0, angle, 0.0, 0.0)),
  (FordFlags.CANFD, "LateralMotionControl2",
   lambda packer, can, angle: fordcan_ext.create_lat_ctl2_msg(packer, can, 1, 2, 1, 0.0, angle, 0.0, 0.0, 0)),
])
def test_lateral_path_angle_clamp_prevents_can_sign_wrap(monkeypatch, flags, msg_name, builder):
  ext = LateralAngleExt()
  cp = SimpleNamespace(carFingerprint=CAR.FORD_EDGE_MK2, flags=flags, safetyConfigs=[None])
  ext.CP = cp
  ext.sm = {
    "liveDelay": SimpleNamespace(lateralDelay=0.1),
  }
  ext.model = None
  ext.lp = None
  ext.ss = None
  ext.lane_change_factor_bp = [4.4, 40.23]
  ext.lane_change_factor_low = 0.95
  ext.get_current_curvature = lambda cs: 0.0
  monkeypatch.setattr(ext.human_turn_detector, "update", lambda *args, **kwargs: False)

  can = CanBus(CP=cp)
  packer = CANPacker(DBC[CAR.FORD_EDGE_MK2][Bus.pt])
  parser = CANParser(DBC[CAR.FORD_EDGE_MK2][Bus.pt], [(msg_name, 20)], can.main)
  cc = SimpleNamespace(latActive=True)

  for step, curv in enumerate([0.12, -0.12], start=1):
    ext.path_angle_last = 0.449 if curv > 0 else -0.449
    ext._desired_curvature_last = curv
    ext.stall_blip_frames_left = 0
    ext.press_timer_s = 0.0
    cs = SimpleNamespace(out=SimpleNamespace(vEgo=5.0, steeringPressed=False, leftBlinker=False, rightBlinker=False,
                                           steeringAngleDeg=0.0, steeringTorque=0.0, yawRate=0.0, vEgoRaw=5.0))
    res = ext.update_angle_strategy(cc, cs, SimpleNamespace(curvature=curv), cp)
    assert abs(res.path_angle) == pytest.approx(PATH_ANGLE_LIMIT)
    msg = builder(packer, can, -res.path_angle)
    parser.update([step * 50_000_000, [msg]])
    decoded = parser.vl[msg_name]["LatCtlPath_An_Actl"]
    assert -PATH_ANGLE_LIMIT - 1e-3 <= decoded <= PATH_ANGLE_LIMIT + 1e-3
    assert decoded * (-res.path_angle) > 0.0
