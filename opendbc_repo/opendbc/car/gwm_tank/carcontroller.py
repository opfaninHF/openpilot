"""GWM longitudinal, lateral and cruise button control."""
import math
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.gwm_tank import gwmcan
from opendbc.car.gwm_tank.grade_request import grade_extra_pct
from opendbc.car.gwm_tank.protocol import ProtocolRecorder, TemplateFreshness, raptor_neutral_torque
from opendbc.car.gwm_tank.values import CarControllerParams, CanBus, GwmSafetyFlags
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_driver_steer_torque_limits

LongCtrlState = structs.CarControl.Actuators.LongControlState


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self.CAN = CanBus
    self.long_state_owner = bool(CP.openpilotLongitudinalControl and CP.safetyConfigs and
                                 (CP.safetyConfigs[-1].safetyParam & GwmSafetyFlags.LONG_STATE_OWNER.value))

    self.long_counter = 0
    self.long_was_active = False
    self.steer_counter = 0
    self.steer_was_active = False
    self.apply_torque_last = 0
    self.accel_last = 0.0
    self.gas_last = 0.0
    self.brake_last = 0.0
    self.protocol_recorder = ProtocolRecorder()
    self.last_sent_acc = b''
    self.last_sent_steer = b''
    self.acc_template_guard = TemplateFreshness()
    self.steer_template_guard = TemplateFreshness()
    self.eps_template_guard = TemplateFreshness()

  def update(self, CC: structs.CarControl, CC_SP: structs.CarControlSP, CS, now_nanos: int):
    can_sends = []

    # stock camera frames to preserve LIVE_TAIL / pass-through bytes
    stock_acc = dict(getattr(CS, "acc_stock_values", {}))
    stock_steer = dict(getattr(CS, "steer_stock_values", {}))

    actuators = CC.actuators
    stock_holds_control = (stock_acc.get("BRAKE_OR_GAS_REQ"), stock_acc.get("LONG_STATE")) in self.params.STOCK_LONG_STATES
    # The AP stalk engages host control independently of factory ACC. Accelerator
    # input overrides longitudinal control only; braking still releases both axes.
    controls_available = not CS.out.brakePressed and CS.out.canValid
    engaged = CC.enabled and controls_available
    acc_fresh = self.acc_template_guard.update(CS.acc_stock_data, CS.acc_stock_timestamp, CS.can_input_timestamp, now_nanos)
    steer_fresh = self.steer_template_guard.update(CS.steer_stock_data, CS.steer_stock_timestamp, CS.can_input_timestamp, now_nanos)
    eps_fresh = self.eps_template_guard.update(CS.eps_stock_data, CS.eps_stock_timestamp, CS.can_input_timestamp, now_nanos)
    # V3.2.6 test mode: when Panda is configured for host state ownership, OP
    # remains the longitudinal authority through OEM launch/hold state codes.
    # Panda still validates the command, pedals, limits, and control permission.
    long_active = (self.CP.openpilotLongitudinalControl and engaged and CC.longActive and
                   not CS.out.gasPressed and not CS.out.steerFaultPermanent and acc_fresh and
                   (self.long_state_owner or not stock_holds_control))
    # card can see the new CAN fault before controlsd's next carControl update.
    # Do not actuate an older latActive request through that race window.
    lat_active = (engaged and CC.latActive and steer_fresh and eps_fresh and
                  not CS.out.steerFaultPermanent and not CS.out.steerFaultTemporary and
                  not CS.out.standstill and math.isfinite(CS.out.vEgo) and CS.out.vEgo > .3001)
    raptor_longitudinal = self.packer.dbc.name == gwmcan.RAPTOR_DBC_NAME

    # ---- longitudinal (ACC_CMD, 50 Hz) ----
    if self.frame % self.params.STEER_STEP == 0:
      accel = float(actuators.accel) if long_active else 0.0
      accel = max(self.params.ACCEL_MIN, min(self.params.ACCEL_MAX, accel))
      stopping = actuators.longControlState == LongCtrlState.stopping
      release_long = (self.long_was_active and controls_available and
                      not stock_holds_control and not raptor_longitudinal)
      if acc_fresh and (long_active or release_long):
        if not self.long_was_active and "COUNTER_BRAKE" in stock_acc:
          self.long_counter = (int(stock_acc["COUNTER_BRAKE"]) + 1) % gwmcan.COUNTER_MOD
        command = gwmcan.create_longitudinal_command(
          self.packer, self.CAN, stock_acc, self.long_counter,
          accel, long_active, stopping and long_active, self.params, base=CS.acc_stock_data,
          gas_extra_pct=grade_extra_pct(CC_SP,now_nanos,active=long_active and raptor_longitudinal and not CS.out.standstill,
            speed=CS.out.vEgo,accel=accel,stopping=stopping))
        can_sends.append(command)
        self.last_sent_acc = command[1]
        signals = self.packer.dbc.addr_to_msg[command[0]].sigs
        gas, brake = signals["GAS_CMD"], signals["BRAKE_CMD"]
        self.gas_last = max(0.0, (gas.get_raw_value(command[1]) * gas.factor + gas.offset) / 100)
        self.brake_last = max(0.0, -(brake.get_raw_value(command[1]) * brake.factor + brake.offset) / 100)
        self.long_counter = (self.long_counter + 1) % gwmcan.COUNTER_MOD
      else:
        self.gas_last = self.brake_last = 0.0
      self.long_was_active = long_active
      self.accel_last = accel

    # ---- lateral (STEER_CMD, 50 Hz) ----
    if self.frame % self.params.STEER_STEP == 0:
      if lat_active:
        apply_torque = int(round(float(actuators.torque) * self.params.STEER_MAX))
        apply_torque = apply_driver_steer_torque_limits(
          apply_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)
        if raptor_longitudinal:
          apply_torque = raptor_neutral_torque(apply_torque, self.apply_torque_last, self.params)
      else:
        apply_torque = 0
      if steer_fresh and (lat_active or (self.steer_was_active and controls_available)):
        if not self.steer_was_active and "COUNTER" in stock_steer:
          self.steer_counter = (int(stock_steer["COUNTER"]) + 1) % gwmcan.COUNTER_MOD
        command = gwmcan.create_steer_command(
          self.packer, self.CAN, stock_steer, self.steer_counter,
          apply_torque, lat_active, base=CS.steer_stock_data)
        can_sends.append(command)
        self.last_sent_steer = command[1]
        self.steer_counter = (self.steer_counter + 1) % gwmcan.COUNTER_MOD
      self.steer_was_active = lat_active
      self.apply_torque_last = apply_torque

    # ---- cruise stalk buttons (20 Hz) ----
    if self.frame % self.params.BUTTONS_STEP == 0:
      stock_stalk = dict(getattr(CS, "stalk_stock_values", {}))
      cancel = CC.cruiseControl.cancel
      # In host-owner mode, OP's longitudinal controller issues the launch
      # request. Do not ask the factory camera to resume its ACC state machine.
      resume = CC.cruiseControl.resume and not self.long_state_owner
      if (cancel or resume) and stock_stalk:
        counter = (int(stock_stalk["COUNTER"]) + 1) % gwmcan.COUNTER_MOD
        can_sends.append(gwmcan.create_buttons_command(
          self.packer, self.CAN, stock_stalk, counter,
          cancel=cancel, resume=resume, base=CS.stalk_stock_data))

    self.protocol_recorder.update(dict(
      mono_ns=now_nanos, host_enabled=bool(CC.enabled), factory_acc=bool(CS.out.cruiseState.enabled),
      eps_fault=bool(CS.out.steerFaultPermanent), eps_temporary=bool(CS.out.steerFaultTemporary),
      lat_requested=bool(CC.latActive), long_requested=bool(CC.longActive),
      lat_output_active=bool(lat_active), long_output_active=bool(long_active),
      input_inhibited=not controls_available or not acc_fresh or not steer_fresh or not eps_fresh,
      can_valid=bool(CS.out.canValid), brake=bool(CS.out.brakePressed), gas=bool(CS.out.gasPressed),
      speed=float(CS.out.vEgo), driver_torque=float(CS.out.steeringTorque), torque=self.apply_torque_last,
      acc_timestamp=CS.acc_stock_timestamp, steer_timestamp=CS.steer_stock_timestamp,
      eps_timestamp=CS.eps_stock_timestamp, can_input_timestamp=CS.can_input_timestamp,
      eps=(CS.eps_stock_data or b'').hex(), factory_acc_frame=(CS.acc_state_stock_data or b'').hex(),
      camera_acc=(CS.acc_stock_data or b'').hex(), camera_steer=(CS.steer_stock_data or b'').hex(),
      last_tx_acc=self.last_sent_acc.hex(), last_tx_steer=self.last_sent_steer.hex()))
    self.frame += 1

    new_actuators = structs.CarControl.Actuators()
    new_actuators.accel = self.accel_last
    new_actuators.gas = self.gas_last
    new_actuators.brake = self.brake_last
    new_actuators.torque = self.apply_torque_last / float(self.params.STEER_MAX)
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.longControlState = actuators.longControlState
    return new_actuators, can_sends
