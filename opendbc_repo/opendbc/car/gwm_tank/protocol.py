"""GWM command boundary handling and passive protocol fault evidence."""
import json
from collections import deque

from opendbc.car.carlog import carlog

TEMPLATE_MAX_AGE_NS = 100_000_000


def fresh_template(data: bytes | None, timestamp: int, now_nanos: int) -> bool:
  # A cached payload must not become a new live E2E template indefinitely.
  return data is not None and len(data) == 64 and timestamp > 0 and 0 <= now_nanos - timestamp <= TEMPLATE_MAX_AGE_NS


class TemplateFreshness:
  def __init__(self):
    self.timestamp = 0
    self.received_at = None

  def update(self, data: bytes | None, timestamp: int, can_now: int, local_now: int) -> bool:
    # CAN events use boot time; apply() uses Python monotonic time. Do not
    # subtract these different clock domains (not equivalent after suspend).
    if timestamp > self.timestamp:
      self.timestamp = timestamp
      self.received_at = local_now
    return (timestamp == self.timestamp and fresh_template(data, timestamp, can_now) and
            self.received_at is not None and 0 <= local_now - self.received_at <= TEMPLATE_MAX_AGE_NS)


def raptor_neutral_torque(torque: int, previous: int, limits) -> int:
  """Prefer canonical physical zero to the Raptor's ambiguous +1/raw-zero code.

  In the captures every >=4-frame active +1 sequence preceded an EPS refusal;
  physical-zero sequences did not have that signature. This is a narrow,
  provisional encoder mitigation, not a verified definition of the EPS bit.
  Never exceed the original rate envelope to remove a single transitional +1.
  Zero remains within the driver-torque envelope of the standard limiter.
  """
  if torque != 1:
    return torque
  if previous > 0:
    lower = max(previous - limits.STEER_DELTA_DOWN, -limits.STEER_DELTA_UP)
    upper = previous + limits.STEER_DELTA_UP
  else:
    lower = previous - limits.STEER_DELTA_UP
    upper = min(previous + limits.STEER_DELTA_DOWN, limits.STEER_DELTA_UP)
  return 0 if lower <= 0 <= upper else torque


class ProtocolRecorder:
  """Bounded evidence in the existing card log; no new process or CAN traffic."""
  def __init__(self):
    self.history = deque(maxlen=100)
    self.next_sample = 0
    self.previous_eps = False
    self.previous_acc = None
    self.pending = None
    self.last_trigger = None

  def update(self, sample: dict):
    now = sample['mono_ns']
    reasons = []
    if sample['host_enabled']:
      if sample['eps_fault'] and not self.previous_eps:
        reasons.append('eps_fault_edge')
      if self.previous_acc is True and not sample['factory_acc']:
        reasons.append('factory_acc_falling_edge')
      if sample['input_inhibited'] and self.history and not self.history[-1]['input_inhibited']:
        reasons.append('input_inhibited')
    self.previous_eps = sample['eps_fault']
    self.previous_acc = sample['factory_acc']
    # This cooldown limits log volume only. It never affects fault handling.
    if reasons and (self.last_trigger is None or now - self.last_trigger >= 1_000_000_000):
      self.last_trigger = now
      carlog.warning('gwm_protocol_snapshot ' + json.dumps(dict(phase='before', reasons=reasons,
                      mono_ns=now, samples=[*self.history, sample]), separators=(',', ':')))
      self.pending = dict(phase='after', reasons=reasons, mono_ns=now, samples=[])
    if now >= self.next_sample:
      self.next_sample = now + 20_000_000
      self.history.append(sample)
      if self.pending is not None:
        self.pending['samples'].append(sample)
    if self.pending is not None and now - self.pending['mono_ns'] >= 1_000_000_000:
      carlog.warning('gwm_protocol_snapshot ' + json.dumps(self.pending, separators=(',', ':')))
      self.pending = None
