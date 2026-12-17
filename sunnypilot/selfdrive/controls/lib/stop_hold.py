"""Debounce the release of an existing longitudinal stop request."""


class StopHold:
  def __init__(self):
    self.should_stop = False
    self._release_frames = 0

  def update(self, should_stop: bool, enabled: bool, dt: float) -> bool:
    if not enabled:
      self.should_stop = False
      self._release_frames = 0
      return should_stop
    if should_stop:
      self.should_stop = True
      self._release_frames = 0
    elif self.should_stop:
      self._release_frames += 1
      if self._release_frames >= max(1, round(0.1 / dt)):
        self.should_stop = False
    return self.should_stop
