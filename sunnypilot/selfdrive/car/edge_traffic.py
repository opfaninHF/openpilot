"""Ford Edge gap-button gestures. All state is local to one selfdrived session."""

LONG_PRESS_NS = 500_000_000
MAX_SAMPLE_GAP_NS = 100_000_000
MAX_PRESS_NS = 5_000_000_000


def traffic_weight(v_ego: float) -> float:
  """<=50 km/h 满额生效，50~75 km/h 平滑淡出，>=75 km/h 退回基础档位（与高速滑行 >80.5 km/h 零冲突）。"""
  return max(0.0, min(1.0, (75.0 - v_ego * 3.6) / 25.0))


def traffic_headway(v_ego: float) -> float:
  """参考 FrogPilot1 的 [0, 25 m/s] 速度插值并兼顾锐界制动余量：0 km/h 0.55s -> 90 km/h 1.15s。"""
  return 0.55 + (1.15 - 0.55) * max(0.0, min(1.0, v_ego / 25.0))


class EdgeTrafficMode:
  def __init__(self):
    # Never persist the selection across drives. Only selfdrived's active session owns it.
    self.selected = False
    self._long_active = False
    self._pressed_at: int | None = None
    self._last_sample: int | None = None
    self._can_toggle = False

  @property
  def enabled(self) -> bool:
    return self.selected and self._long_active

  def update(self, now: int, available: bool, long_active: bool, edges: list[bool]) -> bool:
    """Return True only for a completed short press. Never time a hold from repeated frames."""
    self._long_active = available and long_active
    if not available:
      self.selected = False
    if self._last_sample is not None and not 0 < now - self._last_sample <= MAX_SAMPLE_GAP_NS:
      self._pressed_at = None
    self._last_sample = now
    if not available or len(edges) > 1:
      self._pressed_at = None
      return False

    if self._pressed_at is not None:
      self._can_toggle &= long_active or self.selected
      if now - self._pressed_at > MAX_PRESS_NS:
        self._pressed_at = None
    if not edges:
      return False
    if edges[0]:
      # A second down edge without a release is ambiguous: discard the gesture.
      self._pressed_at = now if self._pressed_at is None else None
      # Allow cancellation while paused, but never arm from standby.
      self._can_toggle = long_active or self.selected
      return False
    if self._pressed_at is None:
      return False

    duration = now - self._pressed_at
    self._pressed_at = None
    if duration >= LONG_PRESS_NS:
      if self._can_toggle:
        self.selected = not self.selected
      return False
    self.selected = False
    return True
