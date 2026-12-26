"""Classify raw lamp sequences, not physical stalk detents."""


class SignalPattern:
  STOP_GAP=1.2
  REQUEST_LIFETIME=8.

  def __init__(self):
    self.cycle=0;self.direction=0;self.pulses=0;self.on=False;self.last_on=0;self.last_off=0;self.state='none';self.resolved=0

  def update(self, *, left, right, now_ns, valid):
    if not valid or (left and right):
      self.direction=0;self.pulses=0;self.on=False;self.state='invalid';self.resolved=0
    else:
      direction=1 if left else -1 if right else 0
      lit=bool(direction)
      if lit and (not self.direction or direction!=self.direction or self.state in ('short','ended','invalid','none')):
        self.cycle=(self.cycle+1)&0xFFFFFFFF;self.direction=direction;self.pulses=0;self.on=False;self.resolved=0;self.state='counting'
      if lit and not self.on:
        self.pulses=min(65535,self.pulses+1);self.last_on=now_ns
        self.state='turn' if self.pulses>3 else 'preparing' if self.pulses==3 else 'counting'
      if not lit and self.on:self.last_off=now_ns
      self.on=lit
      off=(now_ns-self.last_off)/1e9 if self.last_off and not lit else 0.
      if not lit and self.direction and off>=self.STOP_GAP and not self.resolved:
        self.state='short' if self.pulses==3 else 'ended';self.resolved=now_ns
      if self.resolved and (now_ns-self.resolved)/1e9>self.REQUEST_LIFETIME:
        self.direction=0;self.state='none'
    off=(now_ns-self.last_off)/1e9 if self.last_off and not self.on else 0.
    return dict(valid=bool(valid and not(left and right)),cycle=self.cycle,direction=self.direction,
      pulses=self.pulses,state=self.state,monoTime=now_ns,offSeconds=max(0.,off))
