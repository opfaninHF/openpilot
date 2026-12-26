import unittest

from opendbc.can import CANDefine, CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.gwm_tank import gwmcan
from opendbc.car.gwm_tank.interface import CarInterface
from opendbc.car.gwm_tank.values import CAR, CanBus, CarControllerParams


DBC_NAME = "gwm_tank_500_pt"


def fresh_inputs(ci, timestamp=1):
  """Controller unit fixtures need valid CAN, matching live runtime inputs."""
  cs=ci.CS
  for name, addr, values in (("acc",0x143,cs.acc_stock_values),("steer",0x12B,cs.steer_stock_values)):
    setattr(cs, name+"_stock_data", ci.CC.packer.make_can_msg(addr, 2, values)[1])
    setattr(cs, name+"_stock_timestamp", timestamp)
  cs.eps_stock_data=ci.CC.packer.make_can_msg(0x147,0,{})[1]
  cs.eps_stock_timestamp=cs.can_input_timestamp=timestamp
  cs.out.canValid=True
  cs.out.vEgo=10.0
  cs.out.standstill=False


class TestTank500(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_NAME)
    fingerprint = {CanBus.main: {0x16F: 64}}
    cp = CarInterface.get_params(CAR.GWM_TANK_500, fingerprint, [], True, True, False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.GWM_TANK_500, fingerprint, [], True, True, False)
    self.interface = CarInterface(cp, cp_sp)
    self.params = CarControllerParams(cp)

  def test_logged_longitudinal_values(self):
    # Physical acceleration and independently read wire counts from Nov 20.
    samples = [
      (-0.001107696, 152, 192), (-0.099866316, 151, 192),
      (-0.549951553, 127, 192), (-2.310510635, 66, 192), (-3.5, 46, 192),
      (0.0, 181, 192), (0.250171691, 181, 992), (1.090174437, 181, 3680),
    ]
    for accel, expected_brake, expected_gas in samples:
      with self.subTest(accel=accel):
        _, data, _ = gwmcan.create_longitudinal_command(self.packer, CanBus, {}, 0, accel, True, False, self.params)
        self.assertEqual(data[13], expected_brake)
        self.assertEqual(((data[27] & 31) << 8) | data[28], expected_gas)
        self.assertEqual(data[9] & 31, 13 if accel < 0 else 12)

  def test_torque_direction_and_release(self):
    for torque, requested in ((100, True), (-100, True), (253, True), (-253, True), (100, False)):
      with self.subTest(torque=torque, requested=requested):
        stock = {"STEER_REQUEST": 1, "BYPASS_ME": 0x81000000000000AD}
        _, data, _ = gwmcan.create_steer_command(self.packer, CanBus, stock, 4, torque, requested)
        raw = ((data[12] & 127) << 3) | (data[13] >> 5)
        self.assertEqual((raw ^ 512) - 512 + 1, torque if requested else 0)
        self.assertEqual(bool(data[15] & 32), requested)
        self.assertEqual(data[15] & 15, 4)
        self.assertEqual(data[23], 0xA4)

  def test_first_can_sample(self):
    stalk = {"STEERING_ANGLE": 28.1, "STEERING_DIRECTION": 1, "STEERING_RATE": 34.2, "RATE_DIRECTION": 2}
    frames = [self.packer.make_can_msg(name, CanBus.main, values) for name, values in (
      ("STEER_AND_AP_STALK", stalk), ("RADAR_BEHIND", {"BSM_LEFT": 3, "BSM_RIGHT": 1}),
      ("LIGHTS", {"LEFT_TURN_SIGNAL": 1}),
    )]
    cs, _ = self.interface.update([(1, frames)])
    self.assertAlmostEqual(cs.steeringAngleDeg, -28.1, places=4)
    self.assertAlmostEqual(cs.steeringRateDeg, -34.2, places=4)
    self.assertTrue(cs.leftBlindspot and cs.leftBlinker)
    self.assertFalse(cs.rightBlindspot or cs.rightBlinker)
    lights_off = self.packer.make_can_msg("LIGHTS", CanBus.main, {"LEFT_TURN_SIGNAL": 0})
    for tick in range(1, 51):
      cs, _ = self.interface.update([(1 + tick * 10_000_000, [lights_off])])
      self.assertEqual(cs.leftBlinker, tick < 50)

  def test_camera_steering_template_preserves_byte_9(self):
    # Two consecutive native camera frames from the Nov 13 route, with bit 2 set then clear.
    parser = CANParser(DBC_NAME, [(0x12B, 0)], CanBus.camera)
    for block, tail, bit in (("d0bc04007fe0000d1479e0700400000d", "0ce3a2ca63aa95d2", 1),
                             ("9eb804007fe0000e3379e0700400000e", "0ce73bcdc967dc7d", 0)):
      data = bytes(8) + bytes.fromhex(block) + bytes(32) + bytes.fromhex(tail)
      self.assertEqual(parser.update([(1, [(0x12B, data, CanBus.camera)])]), {0x12B})
      values = parser.vl[0x12B]
      self.assertEqual(values["CAMERA_B9_BIT2"], bit)
      self.assertEqual(self.packer.make_can_msg(0x12B, CanBus.camera, values)[1], data)
      _, command, _ = gwmcan.create_steer_command(self.packer, CanBus, values, int(values["COUNTER"]), 0, False)
      self.assertEqual(command[9] & 4, data[9] & 4)

  def test_longitudinal_handoff(self):
    cc, cc_sp = structs.CarControl(), structs.CarControlSP()
    cc.enabled = True
    cs = self.interface.CS
    self.interface.update([])
    fresh_inputs(self.interface)
    cs.out.cruiseState.enabled = True
    for active, expected_states in ((False, []), (True, [3]), (False, [2]), (False, [])):
      cc.longActive = active
      cc.actuators.accel = -3.5
      sends = []
      for _ in range(2):
        output, frames = self.interface.CC.update(cc, cc_sp, cs, 0)
        sends.extend(frames)
      self.assertEqual([data[19] >> 4 for addr, data, _ in sends if addr == 0x143], expected_states)
      self.assertFalse(any(addr == 0x147 for addr, _, _ in sends))
      self.assertAlmostEqual(output.brake, 135 / 181 if active else 0, places=6)
      self.assertAlmostEqual(output.gas, 0, places=6)

  def test_rolling_wheel(self):
    for speed, stopped in ((0.05924739, False), (0, True)):
      frame = self.packer.make_can_msg("WHEEL_SPEEDS", CanBus.main, {"REAR_LEFT_WHEEL_SPEED": speed})
      cs, _ = self.interface.update([(1, [frame])])
      self.assertEqual(cs.standstill, stopped)

  def test_host_owner_longitudinal_and_steering_handoff(self):
    cc, cc_sp = structs.CarControl(), structs.CarControlSP()
    cc.enabled = True
    self.interface.update([])
    fresh_inputs(self.interface)
    cs = self.interface.CS
    cs.out.cruiseState.enabled = True
    cc.longActive = True
    cc.actuators.accel = -1.0
    for domain, state, steer, want_steer, want_long in (
      (13, 3, True, True, True), (20, 5, False, True, True), (25, 6, False, False, True),
      (25, 7, False, False, True), (12, 3, False, False, True),
    ):
      cs.acc_stock_values.update({"BRAKE_OR_GAS_REQ": domain, "LONG_STATE": state})
      cc.latActive = steer
      output, frames = self.interface.CC.update(cc, cc_sp, cs, 0)
      ids = [addr for addr, _, _ in frames]
      self.assertEqual(0x12B in ids, want_steer)
      self.assertEqual(0x143 in ids, want_long)
      self.assertNotIn(0x23D, ids)
      self.assertEqual(output.brake > 0, want_long)
      self.interface.CC.update(cc, cc_sp, cs, 0)

  def test_ap_stalk_is_only_enable_source(self):
    def update(counter, **kwargs):
      _, data, _ = gwmcan.create_buttons_command(self.packer, CanBus, {}, counter, **kwargs)
      cs, _ = self.interface.update([(1 + counter * 10_000_000, [(0xA1, data, CanBus.main)])])
      return cs

    self.assertFalse(update(0, resume=True).buttonEnable)
    self.assertTrue(update(1).buttonEnable)
    self.assertFalse(update(2, speed_up=True).buttonEnable)
    self.assertFalse(update(3).buttonEnable)
    self.assertFalse(update(4, speed_down=True).buttonEnable)
    self.assertFalse(update(5).buttonEnable)

  def test_driver_torque_at_threshold(self):
    frame = self.packer.make_can_msg("RX_STEER_RELATED", CanBus.main, {"B_RX_DRIVER_TORQUE": -80})
    for i in range(6):
      cs, _ = self.interface.update([(1 + i * 10_000_000, [frame])])
      self.assertEqual(cs.steeringPressed, i == 5)

  def test_torque_ramp_starts_at_main_engagement(self):
    cc, cc_sp = structs.CarControl(), structs.CarControlSP()
    cc.latActive = True
    cc.actuators.torque = 1.0
    self.interface.update([])
    fresh_inputs(self.interface)
    cs = self.interface.CS
    cs.out.cruiseState.enabled = True
    for enabled, expected in ((False, None), (False, None), (True, 4), (True, 8),
                              (False, 0), (False, None), (True, 4)):
      cc.enabled = enabled
      output, frames = self.interface.CC.update(cc, cc_sp, cs, 0)
      steer = [data for addr, data, _ in frames if addr == 0x12B]
      self.assertEqual(len(steer), int(expected is not None))
      self.assertEqual(output.torqueOutputCan, expected or 0)
      if steer:
        self.assertEqual(bool(steer[0][15] & 0x20), enabled)
      self.interface.CC.update(cc, cc_sp, cs, 0)

  def test_reference_enums(self):
    db = CANDefine(DBC_NAME).dv
    self.assertEqual(db[0x137]["BRAKE_HOLD_STATE"][2], "HELD_AFTER_STOP")
    self.assertEqual(db[0x2AB]["CRUISE_STATE_2"][3], "ACTIVATED")

  def test_reference_only_brake_message(self):
    # No 0x120 on the four routes. Exercise its six reference fields with a fixed vector.
    parser = CANParser(DBC_NAME, [(0x120, 0)], CanBus.main)
    data = bytes.fromhex("a5084000085a0009") + bytes(56)
    self.assertEqual(parser.update([(1, [(0x120, data, CanBus.main)])]), {0x120})
    values = {"SIG_b0": 165, "PEDAL_BRAKE_PRESSED": 1, "SIG_b2": 1,
              "SIG_b4": 2, "SIG_b5": 90, "COUNTER": 9}
    self.assertEqual(parser.vl[0x120], values)
    self.assertEqual(self.packer.make_can_msg(0x120, CanBus.main, values)[1], data)

  def test_driver_cancel_takes_precedence(self):
    stock = {"AP_CANCEL_COMMAND": 1, "AP_INCREASE_DISTANCE_COMMAND": 1}
    _, data, _ = gwmcan.create_buttons_command(self.packer, CanBus, stock, 3, resume=True)
    self.assertEqual(data[5] & 0xE0, 0x60)

  def test_camera_crc_blocks_and_dlc(self):
    # Original camera ACC frame from the Nov 13 route, with a valid CRC in
    # both the configuration block and the cruise-state block.
    data = bytes(8) + bytes.fromhex("bf00047fff00000957801a8000622309") + bytes(40)
    parser = CANParser(DBC_NAME, [(0x2AB, 0)], CanBus.camera)
    self.assertEqual(parser.update([(1, [(0x2AB, data, CanBus.camera)])]), {0x2AB})
    original = dict(parser.vl[0x2AB])
    self.assertEqual(original["CRUISE_STATE_2"], 3)
    for index in (10, 18):
      damaged = bytearray(data)
      damaged[index] ^= 8
      self.assertEqual(parser.update([(2, [(0x2AB, bytes(damaged), CanBus.camera)])]), set())
      self.assertEqual(parser.vl[0x2AB], original)
    self.assertEqual(parser.update([(3, [(0x2AB, data[:32], CanBus.camera)])]), set())

  def test_chassis_counter_rolls_from_14_to_0(self):
    parser = CANParser(DBC_NAME, [(0x245, 0)], CanBus.main)
    for i in range(32):
      frame = self.packer.make_can_msg(0x245, CanBus.main, {})
      self.assertEqual(frame[1][7] & 15, i % 15)
      self.assertEqual(parser.update([(i + 1, [frame])]), {0x245})
    self.assertEqual(parser.message_states[0x245].counter_fail, 0)
    bad = self.packer.make_can_msg(0x245, CanBus.main, {"COUNTER": 15})
    self.assertEqual(parser.update([(33, [bad])]), set())

  def test_first_command_follows_native_counter(self):
    cc, cc_sp = structs.CarControl(), structs.CarControlSP()
    cc.enabled = cc.latActive = cc.longActive = cc.cruiseControl.cancel = True
    cs = self.interface.CS
    # Native Nov 13 stalk frame, followed by the next camera-directed counter.
    stalk = bytes.fromhex("c1029108fc00000b")
    self.interface.update([(1, [(0xA1, stalk, CanBus.main)])])
    fresh_inputs(self.interface)
    cs.acc_stock_values = {"COUNTER_BRAKE": 14}
    cs.out.cruiseState.enabled = True
    cs.steer_stock_values = {"COUNTER": 6}
    _, sends = self.interface.CC.update(cc, cc_sp, cs, 1)
    self.assertEqual([(addr, bus) for addr, _, bus in sends], [(0x143, 0), (0x12B, 0), (0xA1, 2)])
    self.assertEqual([sends[0][1][15] & 15, sends[1][1][15] & 15], [0, 7])
    new_stalk = sends[2][1]
    self.assertEqual(new_stalk[1:5], stalk[1:5])
    self.assertEqual((new_stalk[5], new_stalk[6], new_stalk[7]), (0x40, stalk[6], 12))
    self.assertEqual(new_stalk[0], gwmcan.crc8(new_stalk[1:], gwmcan.STALK_CRC_XOROUT))

  def test_driver_takeover_precedes_next_control_message(self):
    cc, cc_sp = structs.CarControl(), structs.CarControlSP()
    cc.enabled = cc.latActive = cc.longActive = True
    cc.actuators.accel = -1.0
    cc.actuators.torque = 1.0
    self.interface.update([])
    fresh_inputs(self.interface)
    cs = self.interface.CS
    # (cruise, gas, brake, lat_active, long_active). Accelerator is a longitudinal
    # override only (steering stays engaged); brake releases both axes. Engagement
    # is ACC-independent, so cruiseState.enabled does not gate host control.
    for cruise, gas, brake, lat_active, long_active in ((True, False, False, True, True),
                                                        (True, True, False, True, False),
                                                        (False, False, False, True, True),
                                                        (True, False, False, True, True),
                                                        (True, False, True, False, False)):
      cs.out.cruiseState.enabled, cs.out.gasPressed, cs.out.brakePressed = cruise, gas, brake
      output, frames = self.interface.CC.update(cc, cc_sp, cs, 0)
      addrs = [addr for addr, _, _ in frames]
      self.assertEqual(0x12B in addrs, lat_active)
      self.assertEqual(output.torqueOutputCan > 0, lat_active)
      self.assertEqual(output.brake > 0, long_active)
      self.interface.CC.update(cc, cc_sp, cs, 0)


class TestGwmProfiles(unittest.TestCase):
  def test_raptor_gear_and_stalk(self):
    from opendbc.car import Bus
    packer = CANPacker("gwm_haval_raptor_pt")
    model = CAR.GWM_HAVAL_RAPTOR_23_24
    cp = CarInterface.get_params(model, {}, [], True, False, False)
    cps = CarInterface.get_params_sp(cp, model, {}, [], True, False, False)
    ci = CarInterface(cp, cps)
    self.assertNotIn(0x236, ci.can_parsers[Bus.pt].addresses)
    self.assertEqual(ci.update([])[0].gearShifter, structs.CarState.GearShifter.unknown)
    for code, expected in ((0, "park"), (3, "park"), (1, "drive"), (2, "unknown")):
      frame = packer.make_can_msg(0x12F, 0, {"DRIVE_MODE": code})
      self.assertEqual(str(ci.update([(1, [frame])])[0].gearShifter), expected)
    stalk = bytes.fromhex("8200390000030007")
    ci.update([(2, [(0xA1, stalk, 0)])])
    _, data, bus = gwmcan.create_buttons_command(packer, CanBus, ci.CS.stalk_stock_values, 8, cancel=True, base=ci.CS.stalk_stock_data)
    self.assertEqual((data[5], bus), (0x43, 2))

  def test_steer_counter_changes_full_checksum(self):
    block = bytes.fromhex("d0bc04007fe0000d1479e0700400000d")
    template = bytes(8) + block + bytes(40)
    for dbc, xorout in (("gwm_haval_raptor_pt", 0xD5), ("gwm_tank_500_pt", 0x34)):
      packer = CANPacker(dbc)
      parser = CANParser(dbc, [(0x12B, 50)], 2)
      self.assertEqual(parser.update([(1, [(0x12B, template, 2)])]), {0x12B})
      for torque, count in ((32, 14), (-253, 0), (0, 1)):
        _, data, _ = gwmcan.create_steer_command(packer, CanBus, parser.vl[0x12B], count, torque, True, base=template)
        raw = (data[12] & 127) << 3 | data[13] >> 5
        self.assertEqual((raw ^ 512) - 512 + 1, torque)
        self.assertEqual((data[9] & 3) << 6 | data[10] >> 2, (1 - torque) % 256)
        self.assertEqual(data[9] >> 2, (52 - count - int(torque > 0)) % 64)
        self.assertEqual(data[16], gwmcan.crc8(data[17:24], xorout))

  def test_inconsistent_camera_counters_do_not_replace_template(self):
    for dbc in ("gwm_haval_raptor_pt", "gwm_tank_500_pt"):
      parser = CANParser(dbc, [(0x143, 50)], 2)
      packer = CANPacker(dbc)
      frame = packer.make_can_msg(0x143, 2, {"COUNTER_BRAKE": 14})
      self.assertEqual(parser.update([(1, [frame])]), {0x143})
      bad = packer.make_can_msg(0x143, 2, {"COUNTER_BRAKE": 0, "COUNTER_ACC": 3})
      self.assertFalse(parser.update([(2, [bad])]))
      self.assertEqual(parser.message_states[0x143].last_data, frame[1])
      self.assertEqual(parser.update([(3, [packer.make_can_msg(0x143, 2, {"COUNTER_BRAKE": 0})])]), {0x143})

  def test_factory_longitudinal_switch(self):
    for model in CAR:
      cp = CarInterface.get_params(model, {}, [], False, False, False)
      self.assertFalse(cp.openpilotLongitudinalControl)
      self.assertEqual(cp.safetyConfigs[0].safetyParam & 7, 0)
      cps = CarInterface.get_params_sp(cp, model, {}, [], False, False, False)
      ci = CarInterface(cp, cps)
      ci.update([])
      fresh_inputs(ci)
      ci.CS.out.cruiseState.enabled = True
      cc = structs.CarControl(enabled=True, latActive=True, longActive=True)
      _, frames = ci.apply(cc, structs.CarControlSP(), 1)
      self.assertEqual([a for a, _, _ in frames], [0x12B])

  def test_alpha_long_sets_safety_flags(self):
    for model in CAR:
      cp = CarInterface.get_params(model, {}, [], True, False, False)
      self.assertTrue(cp.openpilotLongitudinalControl)
      self.assertEqual(cp.safetyConfigs[0].safetyParam & 7, 7)

  def test_asleep_raptor_fingerprint(self):
    from itertools import cycle
    from opendbc.car.can_definitions import CanData
    from opendbc.car.car_helpers import can_fingerprint

    chassis = [CanData(a, bytes(8 if a in (0x0A1, 0x111, 0x245) else 16 if a == 0x19C else 64), 0)
               for a in (0x060, 0x0A1, 0x103, 0x111, 0x12E, 0x12F, 0x137, 0x13B, 0x147, 0x16F, 0x19C, 0x245)]
    blocks = ("44007fff008c0003ad000000000000038300008000000003", "17007fff008c0004fe00000000000004d000008000000004",
              "0a007fff008c0005e300000000000005cd00008000000005")
    for valid in (True, False):
      sequence = cycle(bytes(8) + bytes.fromhex(block) + bytes(32) for block in blocks)

      def receive(wait_for_one=False, samples=sequence, intact=valid):
        data = bytearray(next(samples))
        if not intact:
          data[13] ^= 1
        return [[*chassis, CanData(0x143, bytes(data), 2)]]

      self.assertEqual(can_fingerprint(receive)[0], CAR.GWM_HAVAL_RAPTOR_23_24 if valid else None)

  def test_raptor_reference_only_layouts(self):
    dbc = "gwm_haval_raptor_pt"
    packer = CANPacker(dbc)
    vectors = ((0x07C, {36: 0x80}, {"SIG_b36": 4}),
               (0x120, {0: 0xA5, 1: 8, 2: 0x40, 4: 8, 5: 0x5A, 7: 9},
                {"SIG_b0": 165, "PEDAL_BRAKE_PRESSED": 1, "SIG_b2": 1, "SIG_b4": 2, "SIG_b5": 90, "COUNTER": 9}),
               (0x236, {13: 0x40}, {"GEAR_POSITION": 2}),
               (0x289, {47: 0xC0}, {"DRIVE_MODE_ENABLED": 1, "SIG_b47_X": 1}))
    for addr, octets, fields in vectors:
      parser = CANParser(dbc, [(addr, 0)], 0)
      wire = bytearray(64)
      for index, value in octets.items():
        wire[index] = value
      self.assertEqual(parser.update([(1, [(addr, bytes(wire), 0)])]), {addr})
      self.assertEqual(parser.vl[addr], fields)
      self.assertEqual(packer.make_can_msg(addr, 0, fields)[1], wire)
