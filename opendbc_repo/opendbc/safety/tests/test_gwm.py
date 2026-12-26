import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.gwm_tank import gwmcan
from opendbc.car.gwm_tank.checksums import BLOCK_XOR
from opendbc.car.gwm_tank.values import CanBus, CarControllerParams, CAR
from opendbc.safety.tests.libsafety import libsafety_py


TANK_PROFILE = (12 << 12) | (181 << 4)


def _params(car):
  cp = structs.CarParams()
  cp.carFingerprint = car
  return CarControllerParams(cp)


def _pack_crc(packer, name, bus, values):
  addr, data, _ = packer.make_can_msg(name, bus, values)
  data = bytearray(data)
  for start, xorout in BLOCK_XOR.get(addr, {}).items():
    data[start] = gwmcan.crc8(bytes(data[start + 1:start + 8]), xorout)
  return addr, bytes(data), bus


def _stalk_packet(packer, counter, bus=CanBus.main, **values):
  values = dict(values)
  values["COUNTER"] = counter
  addr, data, bus = _pack_crc(packer, "STEER_AND_AP_STALK", bus, values)
  return libsafety_py.make_CANPacket(addr, bus, data)


def _stock_acc_packet(packer, counter, domain, state, raptor=False):
  values = {
    "COUNTER_BRAKE": counter, "COUNTER_MID": counter, "COUNTER_ACC": counter,
    "BRAKE_OR_GAS_REQ": domain, "LONG_STATE": state,
    "ACC_MODE": 0 if raptor else 2,
  }
  addr, data, bus = _pack_crc(packer, "ACC_CMD", CanBus.camera, values)
  return libsafety_py.make_CANPacket(addr, bus, data)


class TestGwmReceive(unittest.TestCase):
  def test_pedal_counter_wrap_and_checksum(self):
    safety = libsafety_py.libsafety
    self.assertEqual(safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, TANK_PROFILE | 3), 0)
    packer = CANPacker("gwm_tank_500_pt")
    # The first two pedal blocks each carry the same rolling counter.
    for counter in (13, 14, 0, 1):
      addr, data, bus = _pack_crc(packer, "CAR_OVERALL_SIGNALS2", CanBus.main,
                                  {"COUNTER": counter, "COUNTER_2": counter})
      self.assertTrue(safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, data)))
    damaged = bytearray(data)
    damaged[17] ^= 1  # block 16 CRC/quality
    self.assertFalse(safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, damaged)))
    self.assertFalse(safety.get_controls_allowed())
    self.assertEqual(safety.safety_fwd_hook(2, 0x143), 0)
    self.assertEqual(safety.safety_fwd_hook(0, 0x147), 2)
    self.assertEqual(safety.safety_fwd_hook(0, 0x0A1), 2)

  def test_stock_acc_does_not_engage(self):
    safety = libsafety_py.libsafety
    self.assertEqual(safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, TANK_PROFILE | 3), 0)
    acc = bytes.fromhex("00a00000000c0000fe000c7fff8c000400801a8200612804e600000080000004db50000142500004b6500001650a3004003c7879e000000003a89ab1af192dfb")
    self.assertTrue(safety.safety_rx_hook(libsafety_py.make_CANPacket(0x2AB, CanBus.camera, acc)))
    self.assertFalse(safety.get_controls_allowed())

  def test_moving_on_rear_wheel(self):
    safety = libsafety_py.libsafety
    self.assertEqual(safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, TANK_PROFILE | 7), 0)
    data = bytearray(64)
    data[:8] = bytes.fromhex("57e000e0002071c3")
    data[40:48] = bytes.fromhex("1de000e00308e2c3")
    self.assertTrue(safety.safety_rx_hook(libsafety_py.make_CANPacket(0x13B, 0, data)))
    self.assertTrue(safety.get_vehicle_moving())

  def test_factory_priority_and_command_timeout(self):
    safety = libsafety_py.libsafety
    # Exercise the legacy handoff profile (LONG_CONTROL | LONG_KEEP), without
    # host ACC-state ownership. The current owner profile is covered separately.
    self.assertEqual(safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, TANK_PROFILE | 3), 0)
    self.assertTrue(safety.safety_rx_hook(_stalk_packet(CANPacker("gwm_tank_500_pt"), 0, AP_ENABLE_COMMAND=1)))
    packer = CANPacker("gwm_tank_500_pt")
    self.assertTrue(safety.safety_rx_hook(_stalk_packet(packer, 1)))
    self.assertTrue(safety.get_controls_allowed())

    def host(msg):
      addr, data, bus = msg
      return safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, data))

    demand = gwmcan.create_longitudinal_command(packer, CanBus, {}, 0, -0.5, True, False, _params(CAR.GWM_TANK_500))
    normal = _stock_acc_packet(packer, 0, 13, 3)
    self.assertTrue(safety.safety_rx_hook(normal))
    self.assertEqual(safety.safety_fwd_hook(CanBus.camera, 0x143), CanBus.main)
    self.assertTrue(host(demand))
    self.assertEqual(safety.safety_fwd_hook(CanBus.camera, 0x143), -1)

    for counter, domain, state in ((1, 20, 5), (2, 25, 6), (3, 25, 7)):
      stock_hold = _stock_acc_packet(packer, counter, domain, state)
      self.assertTrue(safety.check_gwm_command_integrity(stock_hold))
      self.assertTrue(safety.safety_rx_hook(stock_hold))
      self.assertTrue(safety.get_gwm_stock_holds_control())
      self.assertFalse(safety.get_gwm_acc_tx_active())
      self.assertEqual(safety.safety_fwd_hook(CanBus.camera, 0x143), CanBus.main)
      self.assertFalse(host(demand))

    normal = _stock_acc_packet(packer, 4, 13, 3)
    self.assertTrue(safety.safety_rx_hook(normal))
    self.assertEqual(safety.safety_fwd_hook(CanBus.camera, 0x143), CanBus.main)
    self.assertTrue(host(demand))

    # A partially corrupted OEM hold frame must not steal authority. Blocks 8
    # and 16 can remain valid while block 24 is damaged.
    addr, damaged, bus = _pack_crc(packer, "ACC_CMD", CanBus.camera,
                                   {"COUNTER_BRAKE": 5, "COUNTER_MID": 5, "COUNTER_ACC": 5,
                                    "BRAKE_OR_GAS_REQ": 20, "LONG_STATE": 5, "ACC_MODE": 2})
    damaged = bytearray(damaged)
    damaged[24] ^= 1
    self.assertFalse(safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, damaged)))
    self.assertFalse(safety.get_controls_allowed())
    self.assertEqual(safety.safety_fwd_hook(bus, addr), CanBus.main)
    self.assertFalse(host(demand))
    self.assertTrue(safety.safety_rx_hook(_stalk_packet(packer, 2, AP_ENABLE_COMMAND=1)))
    self.assertTrue(safety.safety_rx_hook(_stalk_packet(packer, 3)))
    self.assertTrue(host(demand))

    normal = _stock_acc_packet(packer, 6, 13, 3)
    self.assertTrue(safety.safety_rx_hook(normal))
    self.assertEqual(safety.safety_fwd_hook(CanBus.camera, 0x143), -1)
    self.assertTrue(host(demand))
    for msg in (demand, gwmcan.create_steer_command(packer, CanBus, {}, 0, 0, True)):
      addr = msg[0]
      safety.set_timer(100000)
      self.assertTrue(host(msg))
      safety.set_timer(139999)
      self.assertEqual(safety.safety_fwd_hook(CanBus.camera, addr), -1)
      safety.set_timer(140000)
      self.assertEqual(safety.safety_fwd_hook(CanBus.camera, addr), CanBus.main)
    self.assertTrue(host(gwmcan.create_steer_command(packer, CanBus, {}, 1, 0, True)))
    self.assertTrue(host(gwmcan.create_steer_command(packer, CanBus, {}, 2, 0, False)))
    self.assertEqual(safety.safety_fwd_hook(CanBus.camera, 0x12B), CanBus.main)
    self.assertEqual(safety.safety_fwd_hook(CanBus.camera, 0x23D), CanBus.main)

  def test_cancel_destination_and_physical_stalk(self):
    safety = libsafety_py.libsafety
    self.assertEqual(safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, TANK_PROFILE | 7), 0)
    packer = CANPacker("gwm_tank_500_pt")
    addr, data, bus = gwmcan.create_buttons_command(packer, CanBus, {}, 12, cancel=True)
    self.assertEqual(bus, CanBus.camera)
    self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, data)))
    self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, CanBus.main, data)))
    physical = libsafety_py.make_CANPacket(addr, CanBus.main, bytes.fromhex("c1029108fc00000b"))
    self.assertEqual(safety.safety_fwd_hook(CanBus.main, addr), CanBus.camera)


class TestGwmTankStalk(unittest.TestCase):
  tank_profile = (12 << 12) | (181 << 4)

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.packer = CANPacker("gwm_tank_500_pt")
    self.counters = {}
    self.select(self.tank_profile | 7)

  def select(self, param):
    self.counters = {}
    self.assertEqual(self.safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, param), 0)

  def _next_counter(self, message):
    counter = self.counters.get(message, 0)
    self.counters[message] = (counter + 1) % 15
    return counter

  def receive(self, message, bus=CanBus.main, **values):
    values = dict(values)
    if message == "STEER_AND_AP_STALK":
      if "COUNTER" not in values:
        values["COUNTER"] = self._next_counter(message)
    elif message in ("CAR_OVERALL_SIGNALS2", "ACC"):
      if "COUNTER" not in values and "COUNTER_2" not in values:
        counter = self._next_counter(message)
        values["COUNTER"] = counter
        values["COUNTER_2"] = counter
    addr, data, bus = _pack_crc(self.packer, message, bus, values)
    return self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, data))

  def test_release_and_driver_takeover(self):
    addr, data, bus = gwmcan.create_longitudinal_command(self.packer, CanBus, {}, 0, -0.5, True, False, _params(CAR.GWM_TANK_500))
    brake_request = libsafety_py.make_CANPacket(addr, bus, data)
    stalk = "STEER_AND_AP_STALK"

    # Set-speed buttons are not engagement sources.
    for button in ("AP_INCREASE_SPEED_COMMAND", "AP_DECREASE_SPEED_COMMAND"):
      with self.subTest(button=button):
        self.select(self.tank_profile | 7)
        self.assertTrue(self.receive(stalk, **{button: 1}))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertTrue(self.receive(stalk))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertFalse(self.safety.safety_tx_hook(brake_request))

    # Clean AP press/release engages.
    self.select(self.tank_profile | 7)
    self.assertTrue(self.receive(stalk, AP_ENABLE_COMMAND=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.receive(stalk))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.safety_tx_hook(brake_request))

    # Cancel disarms immediately.
    self.assertTrue(self.receive(stalk, AP_CANCEL_COMMAND=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.safety_tx_hook(brake_request))

    # A clean AP press/release re-engages; brake then releases both axes.
    self.select(self.tank_profile | 7)
    self.assertTrue(self.receive(stalk, AP_ENABLE_COMMAND=1))
    self.assertTrue(self.receive(stalk))
    self.assertTrue(self.safety.safety_tx_hook(brake_request))
    self.assertTrue(self.receive("CAR_OVERALL_SIGNALS2", BRAKE_PRESSED=1))
    self.assertTrue(self.receive("CAR_OVERALL_SIGNALS2", BRAKE_PRESSED=0))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.safety_tx_hook(brake_request))

    # Cancel during the AP press must prevent the release edge from engaging.
    self.select(self.tank_profile | 7)
    self.assertTrue(self.receive(stalk, AP_ENABLE_COMMAND=1, AP_CANCEL_COMMAND=1))
    self.assertTrue(self.receive(stalk))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_stalk_integrity_and_profile_selection(self):
    stalk = "STEER_AND_AP_STALK"
    addr, data, bus = self.packer.make_can_msg(stalk, CanBus.main, {"AP_ENABLE_COMMAND": 1})
    bad_crc = bytes([data[0] ^ 1]) + data[1:]
    self.assertFalse(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, bad_crc)))
    self.assertFalse(self.receive(stalk, AP_ENABLE_COMMAND=1, COUNTER=15))
    self.assertTrue(self.receive(stalk, CanBus.camera, AP_ENABLE_COMMAND=1))
    self.assertTrue(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, data + bytes(8))))
    self.assertTrue(self.receive(stalk, COUNTER=0))
    self.assertFalse(self.safety.get_controls_allowed())

    for param in (self.tank_profile, (140 << 4) | 7):
      with self.subTest(param=param):
        self.select(param)
        self.assertTrue(self.receive(stalk, AP_ENABLE_COMMAND=1))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertTrue(self.receive(stalk))
        self.assertTrue(self.safety.get_controls_allowed())

  def test_accelerator_releases_only_longitudinal(self):
    stalk = "STEER_AND_AP_STALK"
    self.select(self.tank_profile | 7)
    self.assertTrue(self.receive(stalk, AP_ENABLE_COMMAND=1))
    self.assertTrue(self.receive(stalk))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.receive("CAR_OVERALL_SIGNALS2", GAS_POSITION=5))
    self.assertTrue(self.safety.get_controls_allowed())
    _, brake_data, brake_bus = gwmcan.create_longitudinal_command(
      self.packer, CanBus, {}, 0, -0.5, True, False, _params(CAR.GWM_TANK_500))
    self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x143, brake_bus, brake_data)))
    _, steer_data, steer_bus = gwmcan.create_steer_command(self.packer, CanBus, {}, 0, 0, True)
    self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x12B, steer_bus, steer_data)))


class TestGwmRaptorLongitudinal(unittest.TestCase):
  """Raptor uses different brake/gas neutrals (140 / 0) carried in safetyParam."""

  def test_raptor_longitudinal_allowed(self):
    safety = libsafety_py.libsafety
    # flags=7, brake_neutral=140 (bits 4-11), gas_neutral=0 (bits 12-15)
    param = 7 | (140 << 4) | (0 << 12)
    self.assertEqual(safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, param), 0)
    # Real driving-capture frames (brake released, cruise engaged).
    wheel = bytes.fromhex("af63ba63b6331cc138000104000028010000000000000000551770177000000100000000000000006363b663ba63f4c1000000000000000006e95c95958de252")
    overall = bytes.fromhex("5a4b08008380380c4d0034b0073ffe8c4674e4b04b1c4b0c7c7d07d07d07d00cf6ffff3fff28000ca07ffc000000023cc91004b00000080cff00000000000000")
    steerrel = bytes.fromhex("380200000000400e9b806005dc05d79e220000050009040e00000000000000000000000000000000000000000000000000000000000000000000000000000000")
    acc = bytes.fromhex("00a00000000c0000fe000c7fff8c000400801a8200612804e600000080000004db50000142500004b6500001650a3004003c7879e000000003a89ab1af192dfb")
    self.assertTrue(safety.safety_rx_hook(libsafety_py.make_CANPacket(0x13B, 0, wheel)))
    self.assertTrue(safety.safety_rx_hook(libsafety_py.make_CANPacket(0x060, 0, overall)))
    self.assertTrue(safety.safety_rx_hook(libsafety_py.make_CANPacket(0x147, 0, steerrel)))
    self.assertTrue(safety.safety_rx_hook(libsafety_py.make_CANPacket(0x2AB, 2, acc)))
    self.assertFalse(safety.get_controls_allowed())
    packer = CANPacker("gwm_haval_raptor_pt")
    self.assertTrue(safety.safety_rx_hook(_stalk_packet(packer, 0, AP_ENABLE_COMMAND=1)))
    self.assertTrue(safety.safety_rx_hook(_stalk_packet(packer, 1)))
    self.assertTrue(safety.get_controls_allowed())
    raptor_params = _params(CAR.GWM_HAVAL_RAPTOR_23_24)
    _, brake, _ = gwmcan.create_longitudinal_command(packer, CanBus, {}, 0, -1.0, True, False, raptor_params)
    self.assertEqual(brake[13], 123)  # Raptor brake byte for ~-12% (per-car brake ladder)
    self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(0x143, 0, brake)))
    _, gas, _ = gwmcan.create_longitudinal_command(packer, CanBus, {}, 0, 1.0, True, False, raptor_params)
    self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(0x143, 0, gas)))

  def test_raptor_transition_priority_by_profile(self):
    safety = libsafety_py.libsafety
    packer = CANPacker("gwm_haval_raptor_pt")
    _, data, _ = gwmcan.create_longitudinal_command(packer, CanBus, {}, 0, -1.0, True, False, _params(CAR.GWM_HAVAL_RAPTOR_23_24))
    command = libsafety_py.make_CANPacket(0x143, 0, data)
    normal = _stock_acc_packet(packer, 0, 13, 0, raptor=True)
    hold = _stock_acc_packet(packer, 1, 20, 0, raptor=True)
    for param, owner in ((3 | (140 << 4), False), (7 | (140 << 4), True)):
      with self.subTest(owner=owner):
        self.assertEqual(safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, param), 0)
        safety.set_controls_allowed(True)
        self.assertTrue(safety.safety_rx_hook(normal))
        self.assertEqual(safety.safety_fwd_hook(CanBus.camera, 0x143), CanBus.main)
        self.assertTrue(safety.safety_tx_hook(command))
        # Host owner keeps the command latch active through OEM hold states.
        self.assertTrue(safety.safety_rx_hook(hold))
        self.assertEqual(safety.safety_fwd_hook(CanBus.camera, 0x143), -1 if owner else CanBus.main)
        self.assertEqual(safety.safety_tx_hook(command), owner)
