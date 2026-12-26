"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import pyray as rl
from dataclasses import dataclass
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr_noop


METRIC_HEIGHT = 126
METRIC_MARGIN = 30
METRIC_START_Y = 300

BT_ICON_SIZE = 30
BT_ICON_X = 250  # right of the signal dots, clear of the mic indicator
BT_ICON_Y = 195
BT_POLL_SECONDS = 1.0
BT_WAITING_OPACITY = 0.35


# Color scheme
class Colors:
  WHITE = rl.WHITE
  WHITE_DIM = rl.Color(255, 255, 255, 85)
  GRAY = rl.Color(84, 84, 84, 255)

  # Status colors
  GOOD = rl.WHITE
  WARNING = rl.Color(218, 202, 37, 255)
  DANGER = rl.Color(201, 34, 49, 255)

  # UI elements
  METRIC_BORDER = rl.Color(255, 255, 255, 85)
  BUTTON_NORMAL = rl.WHITE
  BUTTON_PRESSED = rl.Color(255, 255, 255, 166)


@dataclass(slots=True)
class MetricData:
  label: str
  value: str
  color: rl.Color

  def update(self, label: str, value: str, color: rl.Color):
    self.label = label
    self.value = value
    self.color = color


class SidebarSP:
  def __init__(self):
    self._bt_img = gui_app.texture("../../sunnypilot/selfdrive/assets/offroad/icon_bluetooth.png", BT_ICON_SIZE, BT_ICON_SIZE)
    self._bt_state = "hidden"
    self._bt_polled_at = float("-inf")

  def _draw_bluetooth_indicator(self, rect: rl.Rectangle):
    now = time.monotonic()
    if now - self._bt_polled_at >= BT_POLL_SECONDS:
      self._bt_polled_at = now
      self._bt_state = "hidden"
    if self._bt_state == "hidden":
      return
    alpha = 255 if self._bt_state == "connected" else int(255 * BT_WAITING_OPACITY)
    rl.draw_texture_ex(self._bt_img, rl.Vector2(rect.x + BT_ICON_X, rect.y + BT_ICON_Y), 0.0, 1.0, rl.Color(255, 255, 255, alpha))
