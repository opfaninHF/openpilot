"""GWM Tank 500 and Haval Raptor platform definitions.

Independent adaptation for zhpilot, derived from the vehicle CAN protocol
(see gwm_tank_500_pt.dbc). CAN-FD, 64-byte frames, camera on bus 2.
"""
from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car import structs
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarHarness, CarDocs, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig

Ecu = CarParams.Ecu
GearShifter = structs.CarState.GearShifter


class CanBus:
  main = 0      # vehicle bus (powertrain / chassis / ESP)
  camera = 2    # front camera / ADAS bus (ACC_CMD, STEER_CMD, LATERAL_STATE originate here)


class GwmFlags(IntFlag):
  """Car-level flags."""
  NONE = 0
  HAS_BSM = 1


class GwmSafetyFlags(IntFlag):
  """Flags passed to the panda safety model (gwm.h) via safetyParam."""
  LONG_CONTROL = 1     # openpilot longitudinal control enabled
  LONG_KEEP = 2        # keep stock longitudinal state machine alive
  LONG_STATE_OWNER = 4 # openpilot owns the ACC state bytes
  STALK_BLIND = 8      # blind the stalk/buttons path to the camera while engaged


@dataclass
class CarControllerParams:
  # Longitudinal limits (m/s^2), from the stock ACC envelope observed on the bus.
  ACCEL_MIN = -3.5
  ACCEL_MAX = 2.5

  # Lateral torque command limits (raw torque units on STEER_CMD).
  STEER_MAX = 253
  STEER_DELTA_UP = 4
  STEER_DELTA_DOWN = 6
  STEER_ERROR_MAX = 80
  STEER_DRIVER_ALLOWANCE = 50
  STEER_DRIVER_MULTIPLIER = 2
  STEER_DRIVER_FACTOR = 1
  STEER_THRESHOLD = 80
  STEER_STEP = 2          # STEER_CMD at 50 Hz (every 2nd 100 Hz tick)
  BUTTONS_STEP = 5        # stalk/button commands at 20 Hz

  def __init__(self, CP):
    # Per-car longitudinal actuator calibration (decel -> brake%, accel -> gas%),
    # measured from each car's stock ACC. Same pattern as GM's GAS/BRAKE lookups.
    # The brake/gas wire scaling (neutral, factor) comes from each car's DBC.
    if CP.carFingerprint == CAR.GWM_HAVAL_RAPTOR_23_24:
      # The factory leaves LONG_STATE at zero through launch, transition and hold.
      self.STOCK_LONG_STATES = {(20, 0), (21, 0), (25, 0)}
      # Raptor is much more brake-sensitive than Tank (~5% vs ~28% at 0.4 m/s^2).
      self.BRAKE_LADDER_ABS = (0.0, 0.226, 0.401, 0.635, 0.94, 1.264, 1.717, 2.223, 2.705, 3.295, 3.5)
      self.BRAKE_LADDER_PCT = (0.0, 3.35, 5.26, 7.6, 11.6, 15.28, 21.73, 28.95, 35.5, 44.55, 47.7)
      # Raptor needs far less gas than Tank for the same accel (open-loop estimate
      # from the driving log; refine with closed-loop acceleration tests).
      self.GAS_PCT_PER_MS2 = 10.0
    else:
      self.STOCK_LONG_STATES = {(20, 5), (25, 6), (25, 7)}
      self.BRAKE_LADDER_ABS = (0.0, 0.14, 0.4, 1.16, 1.94, 2.24, 3.27, 3.5)
      self.BRAKE_LADDER_PCT = (16.022099447513813, 16.85082872928177, 27.90055248618785,
                               38.67403314917127, 51.65745856353591, 62.707182320441994,
                               71.8232044198895, 74.58563535911603)
      self.GAS_PCT_PER_MS2 = 40.0


@dataclass
class GWMPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: "gwm_tank_500_pt"})


@dataclass
class GWMCarDocs(CarDocs):
  package: str = "all"
  car_parts: CarParts = field(default_factory=lambda: CarParts.common([CarHarness.gwm_tank500]))


class CAR(Platforms):
  GWM_TANK_500 = GWMPlatformConfig(
    [GWMCarDocs("GWM Tank 500 2022-26")],
    # Physical specs for the Tank 500 (large body-on-frame SUV).
    CarSpecs(wheelbase=2.85, steerRatio=19.5),
  )
  GWM_HAVAL_RAPTOR_23_24 = GWMPlatformConfig(
    [GWMCarDocs("GWM Haval Raptor 2023-24")],
    # steerRatio measured from steering-angle -> yaw-rate on the driving capture
    # (median ~17 across the linear tire region), not the Tank value.
    CarSpecs(wheelbase=2.738, steerRatio=17.0),
    dbc_dict={Bus.pt: "gwm_haval_raptor_pt"},
  )


DBC = CAR.create_dbc_map()

# Tank selector on 0x236. On the Raptor's November 27 rlog, 0x12F code 3
# reports park before the change to code 1 (drive), then back to 0 (park).
GEAR_MAP = {0: GearShifter.park, 1: GearShifter.reverse,
            2: GearShifter.neutral, 3: GearShifter.drive}
RAPTOR_GEAR_MAP = {0: GearShifter.park, 1: GearShifter.drive, 3: GearShifter.park}

# Firmware query is not used for fingerprinting this port (CAN fingerprint only);
# kept empty so the FW query path is a no-op.
FW_QUERY_CONFIG = FwQueryConfig(requests=[], fw_version_regex=b".*")
