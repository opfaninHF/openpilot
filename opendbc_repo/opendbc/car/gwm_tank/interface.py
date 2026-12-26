"""GWM car interface (independent zhpilot adaptation, Tank 500 + Haval Raptor)."""
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.gwm_tank.carcontroller import CarController
from opendbc.car.gwm_tank.carstate import CarState
from opendbc.car.gwm_tank.values import DBC, CanBus, CarControllerParams, GwmFlags, GwmSafetyFlags
from opendbc.car.interfaces import CarInterfaceBase


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed):
    return CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "gwm"

    # GWM's camera ACC state can drop out while the host is driving. The AP
    # enable stalk is our engagement source, so model this as openpilot cruise.
    ret.pcmCruise = False

    # Camera-based lead; no parsed radar DBC for this port.
    ret.radarUnavailable = True
    if fingerprint.get(CanBus.main, {}).get(0x16F) == 64:
      ret.flags |= GwmFlags.HAS_BSM.value

    # Lateral: torque command on STEER_CMD (0x12B).
    ret.steerControlType = structs.CarParams.SteerControlType.torque
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
    ret.steerActuatorDelay = 0.3
    ret.steerLimitTimer = 0.4
    ret.steerAtStandstill = True

    ret.longitudinalTuning.kiBP = [0.]
    ret.longitudinalTuning.kiV = [0.6]
    ret.longitudinalActuatorDelay = 0.25
    ret.deprecated.vEgoStopping = 0.25
    ret.deprecated.vEgoStarting = 0.5
    ret.deprecated.stoppingDecelRate = 0.75
    ret.deprecated.startAccel = 1.0
    ret.deprecated.startingState = True
    ret.stopAccel = -0.75

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.gwm)]

    # GWM C3X mode: OP owns speed, following, stop, and launch decisions when
    # the user has explicitly enabled alpha longitudinal control.
    ret.openpilotLongitudinalControl = bool(alpha_long)
    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[-1].safetyParam |= (GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.LONG_KEEP | GwmSafetyFlags.LONG_STATE_OWNER).value

    # Per-car longitudinal scaling for the panda safety model, derived from the
    # DBC so no car-specific constants are hardcoded in the safety code:
    #   bits 4-11 = brake neutral raw, bits 12-15 = gas neutral raw / 16.
    dbc = DBCFile(DBC[candidate][Bus.pt])
    acc_sigs = dbc.addr_to_msg[0x143].sigs
    brake_sig, gas_sig = acc_sigs["BRAKE_CMD"], acc_sigs["GAS_CMD"]
    brake_neutral = int(round((0.0 - brake_sig.offset) / brake_sig.factor))
    gas_neutral = int(round((0.0 - gas_sig.offset) / gas_sig.factor))
    ret.safetyConfigs[-1].safetyParam |= (brake_neutral << 4) | ((gas_neutral // 16) << 12)

    ret.alphaLongitudinalAvailable = True

    return ret
