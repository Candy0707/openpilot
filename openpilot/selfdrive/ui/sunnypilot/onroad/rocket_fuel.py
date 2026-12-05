"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np
import raylib_nb as rl

from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.common.filter_simple import FirstOrderFilter


class RocketFuel:
  def __init__(self):
    # 一階低通濾波器，用來平滑歸一化後的加速度比例（0.0 ~ 1.0）；初始值設為 0.5，啟動靜止時直接停在正中央
    self._percent_filter = FirstOrderFilter(0.5, 0.5, 1 / gui_app.target_fps)

  def _update_state(self):
    # 讀取車輛當前縱向加速度並依 ACCEL_MIN ~ ACCEL_MAX 換算至 0.0 ~ 1.0（aEgo == 0.0 固定對應 0.5）
    aEgo = ui_state.sm['carState'].aEgo
    aEgoPercent = float(np.interp(aEgo, [ACCEL_MIN, 0.0, ACCEL_MAX], [0.0, 0.5, 1.0]))
    self._percent_filter.update(aEgoPercent)

  def _render(self, rect: rl.Rectangle) -> None:
    if not ui_state.rocket_fuel:
      return

    percent = self._percent_filter.x
    status_dot_radius = 16.0

    # 水平靠左對齊 rect 左邊界，垂直位置由下（0.0）往上（1.0）對應
    dot_x = rect.x + status_dot_radius
    dot_height = rect.y + status_dot_radius + (1.0 - percent) * (rect.height - 2.0 * status_dot_radius)

    # 計算偏離中心（0.5）的對稱比例 t in [0.0, 1.0]，並夾取上限防止浮點誤差造成色值溢位：
    # t = 0.0（中心）-> 綠 (0, 255, 0)；t = 0.5 -> 黃 (255, 255, 0)；t = 1.0（上下極端）-> 紅 (255, 0, 0)
    t = min(1.0, abs(percent - 0.5) * 2.0)
    r = int(round(min(1.0, t * 2.0) * 255))
    g = int(round(min(1.0, (1.0 - t) * 2.0) * 255))

    # 圓心色：使用完整飽和與不透明度的綠黃紅漸變色
    center_color = rl.Color(r, g, 0, 255)
    # 外緣色：往深色大幅收斂（保留 35% 亮度且維持不透明），搭配徑向漸變拉出圓球立體感
    edge_color = rl.Color(int(round(r * 0.35)), int(round(g * 0.35)), 0, 255)

    # 單層徑向柔邊陰影：微幅下移並向外淡出至全透明，取代原本 8 層多邊形陰影運算
    rl.draw_circle_gradient(
      rl.Vector2(dot_x, dot_height + 2.0),
      status_dot_radius + 3.0,
      rl.Color(0, 0, 0, 128),
      rl.Color(0, 0, 0, 0),
    )
    # 繪製加速度圓球（符合 raylib_nb 4 參數簽名：center, radius, inner, outer）
    rl.draw_circle_gradient(rl.Vector2(dot_x, dot_height), status_dot_radius, center_color, edge_color)
