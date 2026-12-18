import pytest

from openpilot.sunnypilot.selfdrive.car.edge_traffic import EdgeTrafficMode, traffic_headway, traffic_weight


class TestEdgeTraffic:
  def setup_method(self):
    self.mode = EdgeTrafficMode()
    self.now = 1_000_000_000

  def sample(self, *edges, ms=10, available=True, active=True):
    self.now += ms * 1_000_000
    return self.mode.update(self.now, available, active, list(edges))

  def press(self, ms, active=True):
    assert not self.sample(True, active=active)
    while ms > 10:
      assert not self.sample(active=active)
      ms -= 10
    return self.sample(False, ms=ms, active=active)

  def test_short(self):
    for ms in (67, 69, 110, 129, 499):
      assert self.press(ms)
      assert not self.mode.enabled
      assert not self.sample(False)

  def test_toggle(self):
    assert not self.press(500)
    assert self.mode.enabled
    assert not self.sample(False)
    assert self.mode.enabled
    assert not self.press(2700)
    assert not self.mode.enabled

  def test_short_exits_and_cycles_once(self):
    self.press(800)
    assert self.press(110)
    assert not self.mode.enabled
    assert not self.sample(False)

  def test_longitudinal_required(self):
    assert not self.press(600, active=False)
    assert not self.mode.selected
    assert not self.mode.enabled
    assert self.press(110, active=False)
    self.press(600)
    assert self.mode.enabled
    self.sample(active=False)
    assert not self.mode.enabled
    self.sample(True)
    self.sample(available=False)
    assert not self.sample(False)

  def test_brake_pause_and_manual_resume(self):
    self.press(600)
    for _ in range(3):
      for _ in range(100):
        assert not self.sample(active=False)
        assert self.mode.selected and not self.mode.enabled
      assert not self.sample(active=True)
      assert self.mode.enabled
    assert not self.press(600)
    assert not self.mode.selected
    self.sample(active=False)
    self.sample(active=True)
    assert not self.mode.enabled

  @pytest.mark.parametrize("duration", [110, 500])
  def test_cancel_while_paused(self, duration):
    self.press(700)
    self.sample(active=False)
    assert self.mode.selected
    assert self.press(duration, active=False) == (duration < 500)
    self.sample(active=True)
    assert not self.mode.selected and not self.mode.enabled

  def test_no_memory_after_main_off_or_new_trip(self):
    self.press(700)
    self.sample(active=False)
    assert self.mode.selected
    assert not EdgeTrafficMode().selected
    self.sample(available=False, active=False)
    self.sample(active=True)
    assert not self.mode.selected and not self.mode.enabled

  def test_unpaired_edges_and_stale_data(self):
    assert not self.sample(False)
    self.sample(True)
    assert not self.sample(False, ms=600)
    self.sample(True)
    self.sample(True)
    assert not self.sample(False)
    assert not self.sample(True, False)
    assert not self.press(5100)
    assert not self.mode.enabled

  def test_no_rearm_or_toggle_across_interruption(self):
    self.sample(True)
    for _ in range(30):
      self.sample()
    self.sample(active=False)
    for _ in range(30):
      self.sample()
    assert not self.sample(False)
    assert not self.mode.enabled
    self.press(550)
    assert self.mode.enabled
    assert not EdgeTrafficMode().enabled
    self.sample(available=False)
    assert not self.mode.enabled

  def test_profile(self):
    assert traffic_headway(0) == pytest.approx(0.55)
    assert traffic_headway(30 / 3.6) == pytest.approx(0.75)
    assert traffic_headway(90 / 3.6) == pytest.approx(1.15)
    for kph, expected in ((0, 1.0), (30, 1.0), (50, 1.0), (62.5, 0.5), (75, 0.0), (100, 0.0)):
      assert traffic_weight(kph / 3.6) == pytest.approx(expected)
    for base in (0.75, 1.00, 1.25, 1.45):
      for kph in range(150):
        v = kph / 3.6
        target = min(base, traffic_headway(v))
        gap = base + traffic_weight(v) * (target - base)
        assert 0.55 <= gap <= base
        if kph >= 75:
          assert gap == base
