"""GWM Tank 500 and Haval Raptor CarState.

Signal mappings verified against stock rlog + carState:
  - wheel speeds (0x13B) -> vEgo (corr 1.000)
  - steering angle and rate (0x0A1, separate magnitude and direction)
  - driver torque (0x147, 11-bit signed) -> steeringTorque (corr 0.999)
  - brake pressed (0x060 bit) -> brakePressed (match 1.000)
  - gas position (0x060) > 0 -> gasPressed (match 0.999)
  - cruise state (0x2AB) -> cruiseState (enabled match 0.998)
"""
from opendbc.can import CANParser
from opendbc.car import Bus, structs, create_button_events
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gwm_tank.values import CAR, DBC, CanBus, CarControllerParams, GEAR_MAP, GwmFlags, RAPTOR_GEAR_MAP
from opendbc.car.interfaces import CarStateBase
from opendbc.car.gwm_tank.signal_pattern import SignalPattern

GearShifter = structs.CarState.GearShifter
ButtonType = structs.CarState.ButtonEvent.Type

# ACC CRUISE_STATE_2 values: 1=off, 2=standby, 3=active, 5=override/hold
CRUISE_ENABLED = (3, 5)
CRUISE_AVAILABLE = (2, 3, 5)

class CarState(CarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    # stalk button previous states for edge detection
    self.enable_btn_prev = 0
    self.cancel_btn_prev = 0
    self.speed_up_prev = 0
    self.speed_down_prev = 0
    self.gap_up_prev = 0
    self.gap_down_prev = 0
    self.ap_enable_armed = False
    self.ap_enable_release = False
    self.acc_stock_timestamp = 0
    self.steer_stock_timestamp = 0
    self.eps_stock_timestamp = 0
    self.eps_stock_data = None
    self.acc_state_stock_data = None
    self.can_input_timestamp = 0
    self.signal_pattern = SignalPattern()
    self.turn_signal_pattern = {}

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # vehicle speed from the four wheel speeds (kph)
    ws = cp.vl["WHEEL_SPEEDS"]
    v_raw = (ws["FRONT_LEFT_WHEEL_SPEED"] + ws["FRONT_RIGHT_WHEEL_SPEED"] +
             ws["REAR_LEFT_WHEEL_SPEED"] + ws["REAR_RIGHT_WHEEL_SPEED"]) / 4.0
    ret.vEgoRaw = v_raw * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = v_raw == 0
    ret.wheelSpeeds.fl = ws["FRONT_LEFT_WHEEL_SPEED"] * CV.KPH_TO_MS
    ret.wheelSpeeds.fr = ws["FRONT_RIGHT_WHEEL_SPEED"] * CV.KPH_TO_MS
    ret.wheelSpeeds.rl = ws["REAR_LEFT_WHEEL_SPEED"] * CV.KPH_TO_MS
    ret.wheelSpeeds.rr = ws["REAR_RIGHT_WHEEL_SPEED"] * CV.KPH_TO_MS

    # steering
    stalk = cp.vl["STEER_AND_AP_STALK"]
    ret.steeringAngleDeg = stalk["STEERING_ANGLE"] * (-1 if stalk["STEERING_DIRECTION"] else 1)
    ret.steeringRateDeg = stalk["STEERING_RATE"] * (-1 if stalk["RATE_DIRECTION"] else 1)
    ret.steeringTorque = cp.vl["RX_STEER_RELATED"]["B_RX_DRIVER_TORQUE"]
    ret.steeringTorqueEps = cp.vl["RX_STEER_RELATED"]["B_RX_EPS_TORQUE"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) >= CarControllerParams.STEER_THRESHOLD, 5)
    ret.steerFaultPermanent = cp.vl["RX_STEER_RELATED"]["EPS_FAULT_PERMANENT"] == 1

    # pedals
    overall = cp.vl["CAR_OVERALL_SIGNALS2"]
    ret.brakePressed = overall["BRAKE_PRESSED"] == 1
    ret.gasPressed = overall["GAS_POSITION"] > 0.0

    if self.CP.carFingerprint == CAR.GWM_HAVAL_RAPTOR_23_24:
      message, signal, gears = "CAR_OVERALL_SIGNALS", "DRIVE_MODE", RAPTOR_GEAR_MAP
    else:
      message, signal, gears = "GWM_TANK500_GEAR_MAIN", "GEAR_POSITION", GEAR_MAP
    ret.gearShifter = gears.get(cp.vl[message][signal], GearShifter.unknown) if cp.ts_nanos[message][signal] else GearShifter.unknown

    # cruise state (from the camera ACC message)
    acc = cp_cam.vl["ACC"]
    cruise_state = int(acc["CRUISE_STATE_2"])
    ret.cruiseState.enabled = cruise_state in CRUISE_ENABLED
    ret.cruiseState.available = ret.gearShifter == GearShifter.drive
    ret.cruiseState.speed = acc["ACC_SPEED_SELECTION"] * CV.KPH_TO_MS
    ret.cruiseState.standstill = ret.standstill and ret.cruiseState.enabled
    # NOTE: vCruise / vCruiseCluster (kph) are managed by card.py's VCruiseHelper
    # from cruiseState.speed (m/s); do not set them here.

    # body / lights (doorOpen considers all doors)
    lights = cp.vl["LIGHTS"]
    lamp_time=min(cp.ts_nanos['LIGHTS']['LEFT_TURN_SIGNAL'],cp.ts_nanos['LIGHTS']['RIGHT_TURN_SIGNAL'])
    lamp_now=cp._last_update_nanos
    self.turn_signal_pattern=self.signal_pattern.update(left=lights['LEFT_TURN_SIGNAL']==1,
      right=lights['RIGHT_TURN_SIGNAL']==1,now_ns=lamp_now,
      valid=lamp_time>0 and 0<=lamp_now-lamp_time<=300_000_000)
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, lights["LEFT_TURN_SIGNAL"] == 1, lights["RIGHT_TURN_SIGNAL"] == 1)
    if self.CP.flags & GwmFlags.HAS_BSM:
      bsm = cp.vl["RADAR_BEHIND"]
      bsm_time = min(cp.ts_nanos["RADAR_BEHIND"]["BSM_LEFT"], cp.ts_nanos["RADAR_BEHIND"]["BSM_RIGHT"])
      chassis_time = cp.ts_nanos["WHEEL_SPEEDS"]["FRONT_LEFT_WHEEL_SPEED"]
      # Missing/stale optional BSM data must never be interpreted as clear.
      bsm_stale = bsm_time == 0 or chassis_time - bsm_time > 500_000_000
      ret.leftBlindspot = bsm_stale or bool(int(bsm["BSM_LEFT"]) & 1)
      ret.rightBlindspot = bsm_stale or bool(int(bsm["BSM_RIGHT"]) & 2)
    doors = cp.vl["DOOR_DRIVER"]
    ret.doorOpen = any(doors[k] == 1 for k in ("DOOR_DRIVER_OPEN", "DOOR_FRONT_RIGHT_OPEN",
                                               "DOOR_REAR_LEFT_OPEN", "DOOR_REAR_RIGHT_OPEN"))
    ret.seatbeltUnlatched = cp.vl["SEATBELT"]["SEAT_BELT_DRIVER_STATE"] == 1

    # cruise stalk buttons -> buttonEvents (engagement / set-speed / gap)
    enable_btn = int(stalk["AP_ENABLE_COMMAND"])
    cancel_btn = int(stalk["AP_CANCEL_COMMAND"])
    speed_up = int(stalk["AP_INCREASE_SPEED_COMMAND"])
    speed_down = int(stalk["AP_DECREASE_SPEED_COMMAND"])
    gap_up = int(stalk["AP_INCREASE_DISTANCE_COMMAND"])
    gap_down = int(stalk["AP_REDUCE_DISTANCE_COMMAND"])

    if cancel_btn or ret.brakePressed:
      self.ap_enable_armed = False
    elif enable_btn and not self.enable_btn_prev:
      self.ap_enable_armed = True

    # AP enable is momentary. Only a clean press/release may engage openpilot;
    # set-speed buttons remain speed adjustments and cannot arm control.
    self.ap_enable_release = bool(self.enable_btn_prev and not enable_btn and
                                  self.ap_enable_armed and not cancel_btn and not ret.brakePressed)
    if self.ap_enable_release:
      self.ap_enable_armed = False

    ret.buttonEvents = [
      *create_button_events(enable_btn, self.enable_btn_prev, {1: ButtonType.mainCruise}),
      *create_button_events(cancel_btn, self.cancel_btn_prev, {1: ButtonType.cancel}),
      *create_button_events(speed_up, self.speed_up_prev, {1: ButtonType.accelCruise}),
      *create_button_events(speed_down, self.speed_down_prev, {1: ButtonType.decelCruise}),
      *create_button_events(gap_up, self.gap_up_prev, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(gap_down, self.gap_down_prev, {1: ButtonType.gapAdjustCruise}),
    ]
    self.enable_btn_prev = enable_btn
    self.cancel_btn_prev = cancel_btn
    self.speed_up_prev = speed_up
    self.speed_down_prev = speed_down
    self.gap_up_prev = gap_up
    self.gap_down_prev = gap_down

    ret.vehicleSensorsInvalid = False

    # stock camera / stalk samples preserved for the controller (LIVE_TAIL etc.)
    self.acc_stock_values = dict(cp_cam.vl["ACC_CMD"])
    self.steer_stock_values = dict(cp_cam.vl["STEER_CMD"])
    self.stalk_stock_values = dict(stalk) if cp.ts_nanos["STEER_AND_AP_STALK"]["COUNTER"] else {}
    self.acc_stock_data = cp_cam.message_states[0x143].last_data
    self.steer_stock_data = cp_cam.message_states[0x12B].last_data
    self.stalk_stock_data = cp.message_states[0x0A1].last_data
    self.acc_stock_timestamp = cp_cam.ts_nanos["ACC_CMD"]["COUNTER_BRAKE"]
    self.steer_stock_timestamp = cp_cam.ts_nanos["STEER_CMD"]["COUNTER"]
    self.eps_stock_timestamp = cp.ts_nanos["RX_STEER_RELATED"]["A_COUNTER"]
    self.eps_stock_data = cp.message_states[0x147].last_data
    self.acc_state_stock_data = cp_cam.message_states[0x2AB].last_data
    self.can_input_timestamp = max(cp._last_update_nanos, cp_cam._last_update_nanos)

    return ret, ret_sp

  def update_button_enable(self, buttonEvents):
    enabled = self.ap_enable_release
    self.ap_enable_release = False
    return enabled

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    pt_messages = [("CAR_OVERALL_SIGNALS2", 100), ("STEER_AND_AP_STALK", 100),
                   ("WHEEL_SPEEDS", 50), ("RX_STEER_RELATED", 50),
                   ("LIGHTS", 20), ("DOOR_DRIVER", 20), ("SEATBELT", 2)]
    if CP.carFingerprint == CAR.GWM_HAVAL_RAPTOR_23_24:
      pt_messages.append(("CAR_OVERALL_SIGNALS", 50))
    else:
      pt_messages.append(("GWM_TANK500_GEAR_MAIN", 20))
    if CP.flags & GwmFlags.HAS_BSM:
      # This optional body signal is independent of the chassis control streams.
      pt_messages.append(("RADAR_BEHIND", float("nan")))
    cam_messages = [("ACC", 10), ("ACC_CMD", 50), ("STEER_CMD", 50), ("LATERAL_STATE", 20)]
    dbc = DBC[CP.carFingerprint][Bus.pt]
    return {
      Bus.pt: CANParser(dbc, pt_messages, CanBus.main),
      Bus.cam: CANParser(dbc, cam_messages, CanBus.camera),
    }
