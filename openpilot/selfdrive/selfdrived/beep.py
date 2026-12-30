#!/usr/bin/env python3
import os
import subprocess
import time
import threading

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.common.params import Params
EDGE_BEEP_ENABLED_PATH = '/data/params/edge_beep_enabled'

def read_edge_beep_enabled() -> bool:
  try:
    with open(EDGE_BEEP_ENABLED_PATH, 'r', encoding='utf-8') as f:
      return f.read().strip() == '1'
  except OSError:
    return False
from openpilot.common.realtime import Ratekeeper
from openpilot.selfdrive.ui.soundd import read_edge_alert_volume_pct
from openpilot.sunnypilot.selfdrive.ui.quiet_mode import ALERTS_ALWAYS_PLAY

AudibleAlert = car.CarControl.HUDControl.AudibleAlert
GPIO_BEEPER = 42
GPIO_VALUE_PATH = f"/sys/class/gpio/gpio{GPIO_BEEPER}/value"


def get_beep_pattern(alert: int, volume_pct: int) -> list[float]:
  """Return alternating pulse on_s durations (in seconds) scaled by edge_alert_volume (5..100)."""
  pct = max(5, min(100, int(volume_pct)))
  if alert == AudibleAlert.engage:
    if pct <= 25:
      return [max(0.002, pct * 0.00025)]
    if pct <= 60:
      return [0.014]
    return [0.040]
  if alert == AudibleAlert.disengage:
    if pct <= 25:
      ms = max(0.002, pct * 0.0002)
      return [ms, ms]
    if pct <= 60:
      return [0.006, 0.006]
    return [0.010, 0.010]
  if alert in (AudibleAlert.warningSoft, AudibleAlert.warningImmediateSystem, AudibleAlert.warningImmediateUser, AudibleAlert.promptDistracted):
    ms = max(0.006, pct * 0.00018)
    return [ms, ms, ms]
  if alert in (AudibleAlert.refuse, AudibleAlert.prompt, AudibleAlert.promptRepeat):
    if pct <= 25:
      # Startup/prompt cues (e.g. Big Model Loading/Ready): single gentle tick at low volume
      return [max(0.002, pct * 0.0002)]
    if pct <= 60:
      return [0.006, 0.006]
    return [0.010, 0.010, 0.010]
  return []


class Beepd:
  def __init__(self):
    self.current_alert = AudibleAlert.none
    self.params = Params()
    self._lock = threading.Lock()
    self.enable_gpio()

  def enable_gpio(self):
    if not os.path.exists(GPIO_VALUE_PATH):
      try:
        subprocess.run(f"echo {GPIO_BEEPER} | sudo tee /sys/class/gpio/export",
                       shell=True,
                       stderr=subprocess.DEVNULL,
                       stdout=subprocess.DEVNULL,
                       encoding='utf8')
      except Exception:
        pass
    dir_path = f"/sys/class/gpio/gpio{GPIO_BEEPER}/direction"
    try:
      with open(dir_path, "wb") as f:
        f.write(b"out")
    except OSError:
      subprocess.run(f'echo "out" | sudo tee {dir_path}',
                     shell=True,
                     stderr=subprocess.DEVNULL,
                     stdout=subprocess.DEVNULL,
                     encoding='utf8')

  def _write_gpio(self, on: bool) -> None:
    val = b"1" if on else b"0"
    try:
      with open(GPIO_VALUE_PATH, "wb") as f:
        f.write(val)
    except OSError:
      subprocess.run(f'echo "{1 if on else 0}" | sudo tee {GPIO_VALUE_PATH}',
                     shell=True,
                     stderr=subprocess.DEVNULL,
                     stdout=subprocess.DEVNULL,
                     encoding='utf8')

  def _beep(self, on):
    if on and not read_edge_beep_enabled():
      return
    self._write_gpio(bool(on))

  def _play_pattern(self, pattern: list[float]) -> None:
    if not pattern or not read_edge_beep_enabled():
      return
    with self._lock:
      try:
        for idx, dur in enumerate(pattern):
          self._beep(True)
          time.sleep(dur)
          self._beep(False)
          if idx + 1 < len(pattern):
            time.sleep(0.020)
      finally:
        self._write_gpio(False)

  def dispatch_beep(self, func, *args):
    threading.Thread(target=func, args=args, daemon=True).start()

  def update_alert(self, new_alert):
    if new_alert != self.current_alert:
      self.current_alert = new_alert
      if new_alert == AudibleAlert.none:
        return
      if self.params.get_bool("QuietMode") and new_alert not in ALERTS_ALWAYS_PLAY:
        return
      pattern = get_beep_pattern(new_alert, read_edge_alert_volume_pct())
      if pattern:
        print(f"[BEEP] New alert: {new_alert} pattern={pattern}")
        self.dispatch_beep(self._play_pattern, pattern)

  def get_audible_alert(self, sm):
    if sm.updated['selfdriveState']:
      new_alert = sm['selfdriveState'].alertSound.raw
      self.update_alert(new_alert)

  def beepd_thread(self):
    sm = messaging.SubMaster(['selfdriveState'])
    rk = Ratekeeper(20)

    while True:
      sm.update(0)
      self.get_audible_alert(sm)
      rk.keep_time()


def main():
  s = Beepd()
  s.beepd_thread()


if __name__ == "__main__":
  main()
