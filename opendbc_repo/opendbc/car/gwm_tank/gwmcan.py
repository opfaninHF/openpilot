"""GWM CAN encoders (Tank 500 + Haval Raptor). Actuator fields use DBC physical units."""
import numpy as np
import math
from opendbc.car.gwm_tank.checksums import BLOCK_XOR, crc8

# DBC name of the Haval Raptor platform (used to select Raptor-specific longitudinal
# release behavior in the carcontroller).
RAPTOR_DBC_NAME = "gwm_haval_raptor_pt"

# CRC-8 block table for ACC_CMD: (crc_byte, data_start, data_end, xorout)
ACC_CMD_CRC_BLOCKS = [(b, b + 1, b + 7, xorout) for b, xorout in BLOCK_XOR[0x143].items()]

COUNTER_MOD = 15

# longitudinal command encoding
ACC_MODE_STEADY = 2
LONG_STATE_DEMANDING = 3
LONG_STATE_STANDBY = 2

REQ_GAS = 12
REQ_BRAKE = 13

GAS_PCT_MAX = 43.6


def apply_acc_cmd_crcs(dat: bytearray) -> None:
  for cb, s, e, xo in ACC_CMD_CRC_BLOCKS:
    dat[cb] = crc8(bytes(dat[s:e + 1]), xo)


def _set_counter(dat: bytearray, counter: int) -> None:
  c = counter % COUNTER_MOD
  for b in (15, 23, 31):
    dat[b] = (dat[b] & 0xF0) | c


def brake_neutral_raw(brake_factor: float, brake_offset: float) -> int:
  """Wire byte for zero brake, derived from the car's DBC BRAKE_CMD scaling."""
  return int(round((0.0 - brake_offset) / brake_factor))


def brake_cmd_from_accel(accel: float, brake_factor: float, brake_offset: float,
                         ladder_abs: tuple, ladder_pct: tuple) -> int:
  """Map a desired decel (m/s^2, negative) to the b13 brake command byte.

  Interpolates this car's physical brake-percent ladder, then converts to the
  wire byte using its DBC factor/offset. Rounding matches the legacy Tank
  encoder (floor(counts + 0.5)) so Tank output is unchanged.
  """
  neutral = brake_neutral_raw(brake_factor, brake_offset)
  if accel >= 0:
    return neutral
  pct = float(np.interp(-accel, ladder_abs, ladder_pct))
  return neutral - int(np.floor(pct / brake_factor + 0.5))


def create_longitudinal_command(packer, CAN, stock_vals: dict, counter: int,
                                accel: float, active: bool, standstill: bool,
                                params, set_speed_kph: float | None = None, *, base: bytes | None = None, gas_extra_pct: float = 0.0):
  """Build ACC_CMD with brake and accelerator in mutually exclusive domains.

  ``params`` is the car's CarControllerParams: it carries the per-car brake
  ladder and gas feedforward (upstream GM-style lookups); the wire scaling
  (neutral, factor) is read from the car's DBC.
  """
  vals = dict(stock_vals)
  vals["COUNTER_BRAKE"] = counter % COUNTER_MOD
  vals["COUNTER_ACC"] = counter % COUNTER_MOD
  extra = min(10., max(0., gas_extra_pct)) if math.isfinite(gas_extra_pct) and accel>0. and active and not standstill else 0.
  vals["GAS_CMD"] = min(GAS_PCT_MAX, max(0.0, accel * params.GAS_PCT_PER_MS2) + extra) if active else 0.0
  is_raptor = packer.dbc.name == RAPTOR_DBC_NAME
  # Raptor host commands mimic the factory camera frame (acc_mode/long_state 0,
  # STANDSTILL_2 4); the panda safety model validates that shape. Tank uses the
  # openpilot ACC state machine (ACC_MODE_STEADY / LONG_STATE_DEMANDING).
  vals["STANDSTILL_2"] = 4 if is_raptor else (3 if active else 4)
  addr, dat, bus = packer.make_can_msg("ACC_CMD", CAN.main, vals, base=base)
  dat = bytearray(dat)

  braking = accel < 0 and active
  req = REQ_BRAKE if braking else REQ_GAS

  # b9 low5 = request domain
  dat[9] = (dat[9] & 0xE0) | req
  # The reference host uses the neutral acceleration field in pedal-request mode.
  if "REQUEST_FLAGS" in stock_vals and req != stock_vals.get("BRAKE_OR_GAS_REQ"):
    dat[9] = req
    dat[12] &= 0x3F
  dat[10] = 0x7F
  dat[11] = 0xFF
  # brake command (wire byte derived from this car's DBC BRAKE_CMD scaling)
  brake_sig = packer.dbc.addr_to_msg[addr].sigs["BRAKE_CMD"]
  dat[13] = (brake_cmd_from_accel(accel, brake_sig.factor, brake_sig.offset,
                                  params.BRAKE_LADDER_ABS, params.BRAKE_LADDER_PCT)
             if active else brake_neutral_raw(brake_sig.factor, brake_sig.offset))
  if is_raptor:
    # acc_mode = 0, long_state = 0, STANDSTILL_1 = 0 (factory-frame shape)
    dat[17] &= 0x0F
    dat[19] &= 0x0F
    dat[12] &= 0xDF
    # STANDSTILL_3 (b29 bit7): 1 on accelerator request, 0 on brake request
    dat[29] = (dat[29] & 0x7F) | ((0 if braking else 1) << 7)
  else:
    # Mode observed on stock brake requests.
    dat[17] = (dat[17] & 0x0F) | (ACC_MODE_STEADY << 4)
    # LONG_STATE
    long_state = LONG_STATE_DEMANDING if active else LONG_STATE_STANDBY
    dat[19] = (dat[19] & 0x0F) | (long_state << 4)
    # STANDSTILL_3 = b29 bit7, STANDSTILL_1 = b12 bit5
    dat[29] = (dat[29] & 0x7F) | ((0 if active else 1) << 7)
    dat[12] = (dat[12] & 0xDF) | ((1 if standstill else 0) << 5)

  _set_counter(dat, counter)
  apply_acc_cmd_crcs(dat)
  return addr, bytes(dat), bus

# STEER_CMD (0x12B) E2E CRC blocks (verified match 1.000)
STEER_CMD_CRC_BLOCKS = [(b, b + 1, b + 7, xorout) for b, xorout in BLOCK_XOR[0x12B].items()]

# Block-16 xorout for the HOST steer command differs by car EPS E2E profile:
# the camera always emits 0x34, Tank EPS accepts 0x34, Raptor EPS requires 0xD5
# (verified on every forwarded STEER_CMD frame of each car's driving capture).
STEER_BLOCK16_XOROUT_BY_DBC = {"gwm_tank_500_pt": 0x34, "gwm_haval_raptor_pt": 0xD5}

STEER_TORQUE_MAX = 253


def apply_steer_cmd_crcs(dat: bytearray, block16_xorout: int = 0x34) -> None:
  for cb, s, e, xo in STEER_CMD_CRC_BLOCKS:
    if cb == 16:
      xo = block16_xorout
    dat[cb] = crc8(bytes(dat[s:e + 1]), xo)


def steer_basic_checksum(counter: int, steer_req: int, invert_direction: int) -> int:
  return (60 - counter - 8 * steer_req - 2 * invert_direction + steer_req * invert_direction) & 0x3F


def create_steer_command(packer, CAN, stock_vals: dict, counter: int,
                         steer: float, steer_req: bool, *, base: bytes | None = None):
  """Build STEER_CMD (0x12B) preserving the stock camera LIVE_TAIL/bypass.

  steer is the desired torque in raw units (-STEER_TORQUE_MAX..STEER_TORQUE_MAX).
  TORQUE_CMD is a 10-bit signed field (offset 1) spanning b12 low7 + b13 high3.
  """
  c = counter % COUNTER_MOD
  req = int(bool(steer_req))
  vals = dict(stock_vals)
  vals["COUNTER"] = c
  vals["STEER_REQUEST"] = req
  vals["TORQUE_CMD"] = int(max(-STEER_TORQUE_MAX, min(STEER_TORQUE_MAX, steer))) if steer_req else 0
  addr, dat, bus = packer.make_can_msg("STEER_CMD", CAN.main, vals, base=base)
  dat = bytearray(dat)
  # The second counter shares the low nibble of the packed 64-bit block.
  dat[23] = (dat[23] & 0xF0) | c

  # The EPS cross-checks the commanded torque, so these must track it (not the
  # stock camera template): TORQUE_REFLECTED is the 8-bit two's-complement
  # negation of TORQUE_CMD, and INVERT_DIRECTION flags a positive torque.
  # Verified against all 59,917 Raptor frames actually forwarded to the EPS.
  torque_raw = ((dat[12] & 0x7F) << 3) | (dat[13] >> 5)
  torque_signed = torque_raw - 0x400 if torque_raw & 0x200 else torque_raw
  invert_direction = 1 if torque_signed > 0 else 0
  dat[12] = (dat[12] & 0x7F) | (invert_direction << 7)
  reflected = (-torque_signed) & 0xFF
  dat[10] = (dat[10] & 0x03) | ((reflected & 0x3F) << 2)

  # The lowest checksum bit also changes when the host advances the counter.
  bc = steer_basic_checksum(c, req, invert_direction)
  dat[9] = (bc << 2) | (reflected >> 6)

  apply_steer_cmd_crcs(dat, STEER_BLOCK16_XOROUT_BY_DBC[packer.dbc.name])
  return addr, bytes(dat), bus


# STEER_AND_AP_STALK (0xA1), 8-byte frame: CRC(b0) over b1..b7, poly 0x1D init 0 xorout 0x2D
STALK_CRC_XOROUT = BLOCK_XOR[0x0A1][0]


def create_buttons_command(packer, CAN, stock_vals: dict, counter: int,
                           cancel: bool = False, resume: bool = False,
                           speed_up: bool = False, speed_down: bool = False,
                           distance_up: bool = False, distance_down: bool = False, *, base: bytes | None = None):
  vals = dict(stock_vals)
  vals["COUNTER"] = counter % COUNTER_MOD
  cancel = cancel or bool(vals.get("AP_CANCEL_COMMAND"))
  if cancel or resume:
    vals["AP_CANCEL_COMMAND"] = int(cancel)
    vals["AP_ENABLE_COMMAND"] = int(resume and not cancel)
  for signal, requested in (("AP_REDUCE_DISTANCE_COMMAND", distance_down),
                            ("AP_INCREASE_DISTANCE_COMMAND", distance_up),
                            ("AP_DECREASE_SPEED_COMMAND", speed_down),
                            ("AP_INCREASE_SPEED_COMMAND", speed_up)):
    if requested:
      vals[signal] = 1
  # The physical stalk is on chassis bus 0 and its consumer is the camera on bus 2.
  addr, dat, bus = packer.make_can_msg("STEER_AND_AP_STALK", CAN.camera, vals, base=base)
  dat = bytearray(dat)
  dat[0] = crc8(bytes(dat[1:8]), STALK_CRC_XOROUT)
  return addr, bytes(dat), bus
