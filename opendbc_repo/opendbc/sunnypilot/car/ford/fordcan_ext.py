"""
BluePilot Ford CAN message builder extensions (adapted for 3xl).
"""

from opendbc.car.ford.fordcan import CanBus

_BP_LKA_SHADOW_CURVATURE_SCALE = 1e-6  # 1/meter per raw unit, matches ford.h's decode


def create_lka_msg(packer, CAN: CanBus, lat_active: bool, hud_control,
                   angle_mode_engaged: bool = False, shadow_curvature: float = 0.0):
  addr, dat, bus = packer.make_can_msg("Lane_Assist_Data1", CAN.main, {})
  dat = bytearray(dat)

  shadow_curvature_raw = int(round(shadow_curvature / _BP_LKA_SHADOW_CURVATURE_SCALE))
  shadow_curvature_raw = max(-32768, min(32767, shadow_curvature_raw)) & 0xFFFF

  dat[4] |= 1 if angle_mode_engaged else 0
  dat[5] = (shadow_curvature_raw >> 8) & 0xFF
  dat[6] = shadow_curvature_raw & 0xFF

  return addr, bytes(dat), bus


def create_lat_ctl_msg(packer, CAN: CanBus, lat_active: bool, ramp_type: int, precision_type: int,
                       path_offset: float, path_angle: float, curvature: float, curvature_rate: float):
  values = {
    "LatCtlRng_L_Max": 0,
    "HandsOffCnfm_B_Rq": 0,
    "LatCtl_D_Rq": 1 if lat_active else 0,
    "LatCtlRampType_D_Rq": ramp_type,
    "LatCtlPrecision_D_Rq": precision_type,
    "LatCtlPathOffst_L_Actl": path_offset,
    "LatCtlPath_An_Actl": path_angle,
    "LatCtlCurv_NoRate_Actl": curvature_rate,
    "LatCtlCurv_No_Actl": curvature,
  }
  return packer.make_can_msg("LateralMotionControl", CAN.main, values)


def create_lat_ctl2_msg(packer, CAN: CanBus, mode: int, ramp_type: int, precision_type: int,
                        path_offset: float, path_angle: float, curvature: float,
                        curvature_rate: float, counter: int):
  values = {
    "LatCtl_D2_Rq": mode,
    "LatCtlRampType_D_Rq": ramp_type,
    "LatCtlPrecision_D_Rq": precision_type,
    "LatCtlPathOffst_L_Actl": path_offset,
    "LatCtlPath_An_Actl": path_angle,
    "LatCtlCurv_No_Actl": curvature,
    "LatCtlCrv_NoRate2_Actl": curvature_rate,
    "HandsOffCnfm_B_Rq": 0,
    "LatCtlPath_No_Cnt": counter,
  }
  return packer.make_can_msg("LateralMotionControl2", CAN.main, values)
