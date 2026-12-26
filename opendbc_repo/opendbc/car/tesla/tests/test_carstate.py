import unittest
from collections import defaultdict

from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.tesla.carstate import AUTOPILOT_ENGAGED, CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, CAR


class MockParser:
  def __init__(self):
    self.vl = defaultdict(lambda: defaultdict(float))


class TestTeslaCarState(unittest.TestCase):
  def setUp(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[CANBUS.autopilot_party][0x293] = 8  # DAS_settings
    fingerprint[CANBUS.autopilot_party][0x489] = 8  # 3-bit DAS_steeringControlType
    self.CP = CarInterface.get_params(CAR.TESLA_MODEL_3, fingerprint, [], False, False, False)
    self.CP_SP = CarInterface.get_non_essential_params_sp(self.CP, CAR.TESLA_MODEL_3)

    self.pt = MockParser()
    self.ap = MockParser()
    self.pt.vl["DI_state"]["DI_speedUnits"] = 1  # KPH
    # Tesla's settings switch stays on for the whole test. It must not block openpilot.
    self.ap.vl["DAS_settings"]["DAS_autosteerEnabled"] = 1

    self.cs = CarState(self.CP, self.CP_SP)

  def _update(self, autopilot_state: int, steering_type: int = 0, cruise_state: int = 0):
    self.ap.vl["DAS_status"]["DAS_autopilotState"] = autopilot_state
    self.ap.vl["DAS_steeringControl"]["DAS_steeringControlType"] = steering_type
    self.pt.vl["DI_state"]["DI_cruiseState"] = cruise_state
    return self.cs.update({Bus.party: self.pt, Bus.ap_party: self.ap})[0]

  def test_autosteer_setting_on_does_not_block(self):
    for state in (0, 1, 2, 9, 14, 15):  # DISABLED, UNAVAILABLE, AVAILABLE, ABORTED, FAULT, SNA
      self.setUp()
      ret = self._update(state)
      self.assertFalse(ret.invalidLkasSetting, state)

  def test_stock_fsd_or_autosteer_engaged_blocks(self):
    for state in AUTOPILOT_ENGAGED:
      self.setUp()
      ret = self._update(state)
      self.assertTrue(ret.invalidLkasSetting, state)

  def test_stock_steering_before_cruise_stays_blocked_until_released(self):
    # Stock FSD/Autosteer steering starts while cruise is off; panda latches pass-through.
    ret = self._update(0, steering_type=4, cruise_state=0)
    self.assertFalse(ret.invalidLkasSetting)

    # Cruise comes on while stock steering is still latched, so openpilot must not engage.
    ret = self._update(0, steering_type=4, cruise_state=2)
    self.assertTrue(ret.invalidLkasSetting)

    # Stock steering releases; the next cruise can engage.
    ret = self._update(0, steering_type=0, cruise_state=2)
    self.assertFalse(ret.invalidLkasSetting)


if __name__ == "__main__":
  unittest.main()
