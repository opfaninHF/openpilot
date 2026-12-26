import pytest

from opendbc.can import CANPacker
from opendbc.sunnypilot.car import crc8_pedal, create_gas_interceptor_command


@pytest.mark.parametrize(
  ("dbc_name", "counter_signal", "checksum_signal"),
  [
    ("gm_global_a_powertrain_generated", "COUNTER_PEDAL", "CHECKSUM_PEDAL"),
    ("toyota_nodsu_pt_generated", "PEDAL_COUNTER", "PEDAL_CHECKSUM"),
    ("honda_civic_touring_2016_can_generated", "PEDAL_COUNTER", "PEDAL_CHECKSUM"),
  ],
)
def test_gas_interceptor_command_uses_dbc_signal_names(dbc_name, counter_signal, checksum_signal):
  packer = CANPacker(dbc_name)
  address, data, bus = create_gas_interceptor_command(packer, 0.5, 7)

  assert address == 0x200
  assert bus == 0

  msg = packer.dbc.name_to_msg["GAS_COMMAND"]
  assert msg.sigs[counter_signal].get_raw_value(data) == 7
  assert msg.sigs[checksum_signal].get_raw_value(data) == crc8_pedal(data[:-1])
  assert msg.sigs[checksum_signal].get_raw_value(data) != 0
