from opendbc.car.crc import CRC8J1850


GWM_PT_DBCS = frozenset(("gwm_tank_500_pt", "gwm_haval_raptor_pt"))
SYNCED_COUNTERS = {
  0x12B: ("COUNTER", "COUNTER_2"),
  0x13B: ("COUNTER", "COUNTER_X"),
  0x143: ("COUNTER_BRAKE", "COUNTER_MID", "COUNTER_ACC"),
  0x147: ("A_COUNTER", "B_COUNTER"),
  0x2AB: ("COUNTER", "COUNTER_2"),
}

# CRC byte offset and final XOR for each eight-byte block. Bytes 1..7 are
# covered, including the rolling counter. The last live trailer is opaque.
BLOCK_XOR = {
  0x060: {8: 0x95, 16: 0xAE, 24: 0x3A, 32: 0x5F},
  0x0A1: {0: 0x2D},
  0x12B: {0: 0, 8: 0x9B, 16: 0x34, 24: 0, 32: 0, 40: 0, 48: 0},
  0x12E: {0: 0x2C, 16: 0x09},
  0x12F: {8: 0x35, 16: 0x50},
  0x137: {16: 0x9C, 24: 0x70, 40: 0x33},
  0x13B: {0: 0x7F, 40: 0x1A},
  0x143: {0: 0, 8: 0xEF, 16: 0x8A, 24: 0x87, 32: 0, 40: 0, 48: 0},
  0x147: {0: 0xCE, 8: 0x61},
  0x23D: {16: 0x66},
  0x245: {0: 0x82},
  0x2AB: {8: 0x25, 16: 0x40},
}


def crc8(data: bytes | bytearray, xorout: int) -> int:
  crc = 0
  for b in data:
    crc = CRC8J1850[crc ^ b]
  return crc ^ xorout


def gwm_checksum(address: int, sig, data: bytes | bytearray) -> int:
  start = sig.start_bit // 8
  return crc8(data[start + 1:start + 8], BLOCK_XOR[address][start])
