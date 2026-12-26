"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.common.filter_simple import FirstOrderFilter

MIN_BAND_WIDTH = 26
MAX_BAND_WIDTH = 72
DANGER_WIDTH_MULTIPLIER = 1.3
NORMAL_COLOR = rl.Color(255, 176, 32, 255)
DANGER_COLOR = rl.Color(255, 64, 48, 255)
NORMAL_PULSE_RATE = 0.9
DANGER_PULSE_RATE = 2.6


class BlindSpotIndicators:
  def __init__(self):
    self._blind_spot_left_alpha_filter = FirstOrderFilter(0, 0.12, 1 / gui_app.target_fps)
    self._blind_spot_right_alpha_filter = FirstOrderFilter(0, 0.12, 1 / gui_app.target_fps)
    self._left_danger = False
    self._right_danger = False

  def update(self) -> None:
    sm = ui_state.sm
    CS = sm['carState']

    self._blind_spot_left_alpha_filter.update(1.0 if CS.leftBlindspot else 0.0)
    self._blind_spot_right_alpha_filter.update(1.0 if CS.rightBlindspot else 0.0)
    self._left_danger = bool(CS.leftBlindspot and CS.leftBlinker)
    self._right_danger = bool(CS.rightBlindspot and CS.rightBlinker)

  @property
  def detected(self) -> bool:
    return ui_state.blindspot and (self._blind_spot_left_alpha_filter.x > 0.01 or self._blind_spot_right_alpha_filter.x > 0.01)

  def _draw_band(self, rect: rl.Rectangle, left: bool, alpha: float, danger: bool) -> None:
    if alpha < 0.01:
      return

    base_width = max(MIN_BAND_WIDTH, min(MAX_BAND_WIDTH, round(rect.height * 0.06)))
    width = round(base_width * (DANGER_WIDTH_MULTIPLIER if danger else 1.0))
    core_width = max(4, width // 8)
    glow_width = width + max(10, width // 2)
    color = DANGER_COLOR if danger else NORMAL_COLOR
    pulse_rate = DANGER_PULSE_RATE if danger else NORMAL_PULSE_RATE
    pulse = 0.58 + 0.42 * (0.5 - 0.5 * math.cos(rl.get_time() * pulse_rate * 2 * math.pi))

    core = rl.Color(color.r, color.g, color.b, int(255 * alpha * pulse))
    glow = rl.Color(color.r, color.g, color.b, int(90 * alpha * pulse))
    transparent = rl.Color(color.r, color.g, color.b, 0)

    glow_x = rect.x - (glow_width - width) if left else rect.x + rect.width - glow_width
    glow_start, glow_end = (transparent, glow) if left else (glow, transparent)
    rl.draw_rectangle_gradient_h(int(glow_x), int(rect.y), glow_width, int(rect.height),
                                 glow_start, glow_end)

    band_x = rect.x if left else rect.x + rect.width - width
    band_start, band_end = (core, transparent) if left else (transparent, core)
    rl.draw_rectangle_gradient_h(int(band_x), int(rect.y), width, int(rect.height),
                                 band_start, band_end)

    core_x = rect.x if left else rect.x + rect.width - core_width
    rl.draw_rectangle(int(core_x), int(rect.y), core_width, int(rect.height), core)

  def render(self, rect: rl.Rectangle) -> None:
    if not ui_state.blindspot:
      return

    self._draw_band(rect, True, self._blind_spot_left_alpha_filter.x, self._left_danger)
    self._draw_band(rect, False, self._blind_spot_right_alpha_filter.x, self._right_danger)
