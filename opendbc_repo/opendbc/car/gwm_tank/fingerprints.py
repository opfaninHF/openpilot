from opendbc.car.gwm_tank.values import CAR
from opendbc.car.gwm_tank.checksums import BLOCK_XOR, crc8


# Tank 500, isolated PT bus and the same vehicle with the harness relay closed at startup.
_TANK_500_PT = {
  0x060: 64, 0x07C: 64, 0x0A1: 8, 0x0F9: 8, 0x103: 64, 0x111: 8, 0x12E: 64,
  0x12F: 64, 0x137: 64, 0x13B: 64, 0x147: 64, 0x15B: 64, 0x165: 8, 0x16F: 64,
  0x19B: 8, 0x19C: 16, 0x203: 64, 0x221: 8, 0x236: 64, 0x238: 8, 0x243: 64,
  0x245: 8, 0x248: 8, 0x24D: 64, 0x26F: 8, 0x273: 8, 0x274: 64, 0x27F: 16,
  0x287: 16, 0x289: 64, 0x293: 8, 0x295: 8, 0x298: 64, 0x29F: 8, 0x2C3: 64,
  0x2CA: 8, 0x2CD: 8, 0x2EC: 64, 0x2F7: 8, 0x300: 8, 0x319: 16, 0x341: 16,
  0x345: 16, 0x348: 8, 0x351: 16, 0x370: 8, 0x385: 8, 0x395: 16, 0x3E9: 16,
  0x415: 8, 0x461: 16, 0x501: 8,
}
_TANK_500_CAMERA = {
  0x12B: 64, 0x143: 64, 0x18B: 64, 0x19F: 64, 0x222: 64, 0x227: 64, 0x23D: 64,
  0x240: 64, 0x2A2: 48, 0x2AB: 64, 0x2B4: 64, 0x2B8: 64, 0x2CF: 64,
}

FINGERPRINTS = {
  CAR.GWM_TANK_500: [_TANK_500_PT, _TANK_500_PT | _TANK_500_CAMERA],
}


# Haval Raptor 2023-24, from a driving capture (PT bus 0 + camera bus 2).
_RAPTOR_PT = {
  0x060: 64, 0x093: 8, 0x0A1: 8, 0x103: 64, 0x111: 8, 0x127: 8, 0x12E: 64, 0x12F: 64,
  0x137: 64, 0x13B: 64, 0x147: 64, 0x15B: 64, 0x165: 8, 0x16F: 64, 0x19B: 8, 0x19C: 16,
  0x203: 64, 0x238: 8, 0x243: 64, 0x245: 8, 0x24D: 64, 0x25C: 8, 0x26F: 8, 0x27F: 16,
  0x293: 8, 0x295: 8, 0x298: 64, 0x29F: 8, 0x2BB: 64, 0x2C3: 64, 0x2CA: 8, 0x2CD: 8,
  0x2EC: 64, 0x2F7: 8, 0x300: 8, 0x302: 8, 0x319: 16, 0x341: 16, 0x345: 16, 0x351: 16,
  0x370: 8, 0x385: 8, 0x395: 16, 0x3E9: 16, 0x415: 8, 0x461: 16, 0x501: 8,
}
_RAPTOR_CAMERA = {
  0x12B: 64, 0x143: 64, 0x18B: 64, 0x19F: 64, 0x222: 64, 0x227: 64, 0x23D: 64, 0x2AB: 64,
  0x2B4: 64, 0x2B8: 64, 0x2CF: 64,
}

FINGERPRINTS[CAR.GWM_HAVAL_RAPTOR_23_24] = [_RAPTOR_PT, _RAPTOR_PT | _RAPTOR_CAMERA]


def camera_idle_profile(data: bytes) -> tuple[CAR, int] | None:
  """Distinct neutral pedal calibration on the factory camera's idle ACC frame."""
  if len(data) != 64 or data[9] & 31 not in (0, 4, 8):
    return None
  counter = data[15] & 15
  if counter >= 15 or counter != data[23] & 15 or counter != data[31] & 15:
    return None
  for start in (8, 16, 24):
    if data[start] != crc8(data[start + 1:start + 8], BLOCK_XOR[0x143][start]):
      return None
  neutral = data[13], (data[27] & 31) << 8 | data[28]
  model = {(181, 192): CAR.GWM_TANK_500, (140, 0): CAR.GWM_HAVAL_RAPTOR_23_24}.get(neutral)
  return (model, counter) if model is not None else None
