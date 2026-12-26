#!/usr/bin/env python3
import os
import sys
import time

from openpilot.cereal import messaging
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.common.realtime import Priority, config_realtime_process, set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import multilang
from openpilot.selfdrive.ui.layouts.main import MainLayout
from openpilot.selfdrive.ui.ui_state import ui_state

def main():
  cores = {5, }
  # above plannerd and radard
  config_realtime_process(0, Priority.CTRL_HIGH)
  if COMMA_HARDWARE:
    os.sched_setscheduler(0, os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, os.sched_param(Priority.CTRL_HIGH))
    try:
      set_core_affinity(cores)
    except OSError:  # offline in power save, the render loop moves us once it's back
      pass
  # a thread waiting for the GIL takes it from the one holding it after this long
  sys.setswitchinterval(0.001)

  gui_app.init_window("UI")
  main_layout = MainLayout()

  pm = messaging.PubMaster(['uiDebug'])
  for should_render, frame_time, cpu_time in gui_app.render():
    if multilang.consume_reload_request():
      cloudlog.info(f"Rebuilding UI in-process for language: {multilang.language}")
      if hasattr(main_layout, "close"):
        main_layout.close()
      gui_app.reset_nav_stack()
      main_layout = MainLayout()
      continue

    extra_start = time.monotonic()
    ui_state.update()

    if should_render:
      # reaffine after power save offlines our core
      if COMMA_HARDWARE and os.sched_getaffinity(0) != cores:
        try:
          set_core_affinity(list(cores))
        except OSError:
          pass

      extra_cpu = time.monotonic() - extra_start
      msg = messaging.new_message('uiDebug')
      msg.uiDebug.cpuTimeMillis = (cpu_time + extra_cpu) * 1000
      msg.uiDebug.frameTimeMillis = frame_time * 1000
      pm.send('uiDebug', msg)


if __name__ == "__main__":
  main()
