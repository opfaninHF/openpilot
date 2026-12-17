from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold


def test_stop_release_requires_two_consecutive_planner_updates():
  hold = StopHold()
  assert hold.update(True, True, 0.05)
  assert hold.update(False, True, 0.05)
  assert hold.update(True, True, 0.05)
  assert hold.update(False, True, 0.05)
  assert not hold.update(False, True, 0.05)


def test_stop_hold_resets_when_disabled():
  hold = StopHold()
  assert hold.update(True, True, 0.05)
  assert hold.update(True, False, 0.05)
  assert not hold.update(False, True, 0.05)
