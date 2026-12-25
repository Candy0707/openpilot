import time
from collections import deque

import raylib_nb as rl

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ui.ui_state import ui_state

LAYER_INDEX = 0       # 4 層版面中的第幾層（0=最上, 1, 2, 3=最下）
LAYER_GAP = 8.0       # 卡片間距（px）

HISTORY_SEC = 10.0
SAMPLE_DT = 1.0 / gui_app.target_fps
MAX_POINTS = int(HISTORY_SEC / SAMPLE_DT) + 4

V_MIN = -3.0
V_MAX = 3.0
Y_TICKS = (-2.0, -1.0, 0.0, 1.0, 2.0)

# 靜態色彩常數（只建立一次，與 model_view.py 一致）
BG_COLOR = rl.Color(18, 22, 28, 205)
BORDER_COLOR = rl.Color(120, 135, 155, 110)
TITLE_COLOR = rl.Color(235, 240, 248, 240)
MUTED_TEXT_COLOR = rl.Color(170, 180, 195, 210)
VAL_TEXT_COLOR = rl.Color(240, 244, 250, 245)
LABEL_COLOR = rl.Color(200, 210, 222, 230)
GRID_COLOR = rl.Color(150, 165, 185, 55)
MID_GRID_COLOR = rl.Color(175, 190, 210, 105)
BASE_LINE_COLOR = rl.Color(190, 202, 218, 155)

EGO_COLOR = rl.Color(65, 200, 120, 235)
CMD_COLOR = rl.Color(240, 195, 65, 235)
OUT_COLOR = rl.Color(64, 196, 255, 235)

SCALE_TEXT = f"{V_MIN:+.0f}~{V_MAX:+.0f} m/s²"
LEGEND_META = (("EGO", EGO_COLOR), ("CMD", CMD_COLOR), ("OUT", OUT_COLOR))


def _safe_float(v: float) -> float:
  val = float(v)
  return 0.0 if val != val else val


def _clamp(v: float) -> float:
  return V_MIN if v < V_MIN else (V_MAX if v > V_MAX else v)


class TrendRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)

    self.last_a_ego = 0.0
    self.last_accel_cmd = 0.0
    self.last_accel_out = 0.0
    self._last_sample_t = 0.0

    self.ts: deque[float] = deque(maxlen=MAX_POINTS)
    self.a_ego: deque[float] = deque(maxlen=MAX_POINTS)
    self.accel_cmd: deque[float] = deque(maxlen=MAX_POINTS)
    self.accel_out: deque[float] = deque(maxlen=MAX_POINTS)

    # 版面快取（避免撞名 Widget._layout）
    self._cache_key: tuple | None = None
    self._valid_layout = False

  def _update_state(self) -> None:
    sm = ui_state.sm
    updated = False

    if sm.updated['carState']:
      self.last_a_ego = _safe_float(sm['carState'].aEgo)
      updated = True
    if sm.updated['carControl']:
      self.last_accel_cmd = _safe_float(sm['carControl'].actuators.accel)
      updated = True
    if sm.updated['carOutput']:
      self.last_accel_out = _safe_float(sm['carOutput'].actuatorsOutput.accel)
      updated = True

    if not updated:
      return

    now = time.monotonic()
    if (now - self._last_sample_t) < SAMPLE_DT:
      return
    self._last_sample_t = now

    self.ts.append(now)
    self.a_ego.append(_clamp(self.last_a_ego))
    self.accel_cmd.append(_clamp(self.last_accel_cmd))
    self.accel_out.append(_clamp(self.last_accel_out))

    cutoff = now - HISTORY_SEC
    while self.ts and self.ts[0] < cutoff:
      self.ts.popleft()
      self.a_ego.popleft()
      self.accel_cmd.popleft()
      self.accel_out.popleft()

  def _recalc_layout(self, rect: rl.Rectangle, title_text: str) -> None:
    height = (rect.height - 3.0 * LAYER_GAP) / 4.0
    card = rl.Rectangle(rect.x, rect.y + LAYER_INDEX * (height + LAYER_GAP), rect.width, height)

    min_dim = min(card.width, card.height)
    if min_dim <= 4.0:
      self._valid_layout = False
      return

    pad_x = min(16.0, card.width * 0.05)
    pad_y = min(12.0, card.height * 0.05)
    inner_x = card.x + pad_x
    inner_y = card.y + pad_y
    inner_w = card.width - pad_x * 2.0
    inner_h = card.height - pad_y * 2.0

    title_size = int(max(12, min(24, inner_h * 0.09)))
    scale_size = max(10, title_size - 2)
    tick_size = int(max(10, min(14, inner_h * 0.065)))
    legend_size = int(max(11, min(18, min(inner_w * 0.04, inner_h * 0.085))))

    header_h = title_size + 6.0
    footer_h = legend_size + 4.0
    axis_w = measure_text_cached(self._font_semi_bold, "-2.0", tick_size).x + 8.0

    plot_left = inner_x + axis_w
    plot_right = inner_x + inner_w
    plot_top = inner_y + header_h + 4.0
    plot_bottom = inner_y + inner_h - footer_h - 6.0
    plot_w = plot_right - plot_left
    plot_h = plot_bottom - plot_top
    if plot_w <= 4.0 or plot_h <= 4.0:
      self._valid_layout = False
      return

    self._card_rect = card
    self._roundness = min(1.0, 24.0 / min_dim)
    self._title_text = title_text
    self._title_size = title_size
    self._scale_size = scale_size
    self._tick_size = tick_size
    self._legend_size = legend_size

    title_sz = measure_text_cached(self._font_semi_bold, title_text, title_size)
    scale_sz = measure_text_cached(self._font_semi_bold, SCALE_TEXT, scale_size)
    self._title_pos = rl.Vector2(inner_x, inner_y + (header_h - title_sz.y) * 0.5)
    self._scale_pos = rl.Vector2(inner_x + inner_w - scale_sz.x, inner_y + (header_h - scale_sz.y) * 0.5)

    self._plot_left = plot_left
    self._plot_right = plot_right
    self._plot_w = plot_w
    self._plot_bottom = plot_bottom
    self._y_scale = plot_h / (V_MAX - V_MIN)
    self._base_p0 = rl.Vector2(plot_left, plot_bottom)
    self._base_p1 = rl.Vector2(plot_right, plot_bottom)

    # 水平參考格線與刻度
    self._grid_lines = []
    for v in Y_TICKS:
      gy = plot_bottom - (v - V_MIN) * self._y_scale
      is_mid = (v == 0.0)
      tick_text = "0" if is_mid else f"{v:+.0f}"
      tick_sz = measure_text_cached(self._font_semi_bold, tick_text, tick_size)
      self._grid_lines.append((
        rl.Vector2(plot_left, gy),
        rl.Vector2(plot_right, gy),
        1.2 if is_mid else 1.0,
        MID_GRID_COLOR if is_mid else GRID_COLOR,
        tick_text,
        rl.Vector2(plot_left - 6.0 - tick_sz.x, gy - tick_sz.y * 0.5),
      ))

    # 底部橫向圖例位置
    slot_w = inner_w / len(LEGEND_META)
    footer_y = plot_bottom + 6.0
    val_sz = measure_text_cached(self._font_bold, "+0.00", legend_size)
    self._legend_slots = []
    for idx, (name, color) in enumerate(LEGEND_META):
      name_sz = measure_text_cached(self._font_semi_bold, name, legend_size)
      total_w = 10.0 + 5.0 + name_sz.x + 5.0 + val_sz.x
      cur_x = inner_x + (idx + 0.5) * slot_w - total_w * 0.5
      text_y = footer_y + (footer_h - max(name_sz.y, val_sz.y)) * 0.5
      self._legend_slots.append((
        name,
        color,
        rl.Rectangle(cur_x, footer_y + (footer_h - 4.0) * 0.5, 10.0, 4.0),
        rl.Vector2(cur_x + 15.0, text_y),
        rl.Vector2(cur_x + 15.0 + name_sz.x + 5.0, text_y),
      ))

    self._valid_layout = True

  def _draw_series(self, xs: list[float], values: deque[float], color: rl.Color, thickness: float) -> None:
    plot_bottom = self._plot_bottom
    y_scale = self._y_scale
    prev_pt = None
    for x, v in zip(xs, values):
      cur_pt = rl.Vector2(x, plot_bottom - (v - V_MIN) * y_scale)
      if prev_pt is not None:
        rl.draw_line_ex(prev_pt, cur_pt, thickness, color)
      prev_pt = cur_pt

  def _render(self, rect: rl.Rectangle) -> None:
    title_text = tr("Accel")
    key = (rect.x, rect.y, rect.width, rect.height, title_text)
    if key != self._cache_key:
      self._cache_key = key
      self._recalc_layout(rect, title_text)

    if not self._valid_layout:
      return

    # 卡片底色與外框
    rl.draw_rectangle_rounded(self._card_rect, self._roundness, 12, BG_COLOR)
    rl.draw_rectangle_rounded_lines_ex(self._card_rect, self._roundness, 12, 1.5, BORDER_COLOR)

    # 標題列
    rl.draw_text_ex(self._font_semi_bold, self._title_text, self._title_pos, self._title_size, 0.0, TITLE_COLOR)
    rl.draw_text_ex(self._font_semi_bold, SCALE_TEXT, self._scale_pos, self._scale_size, 0.0, MUTED_TEXT_COLOR)

    # 水平參考格線與刻度
    for p0, p1, thick, color, tick_text, tick_pos in self._grid_lines:
      rl.draw_line_ex(p0, p1, thick, color)
      rl.draw_text_ex(self._font_semi_bold, tick_text, tick_pos, self._tick_size, 0.0, MUTED_TEXT_COLOR)
    rl.draw_line_ex(self._base_p0, self._base_p1, 1.5, BASE_LINE_COLOR)

    # 三條加速度曲線
    if len(self.ts) >= 2:
      t0 = self.ts[0]
      dt = self.ts[-1] - t0
      if dt > 1e-6:
        inv_dt = self._plot_w / dt
        xs = [self._plot_left + (t - t0) * inv_dt for t in self.ts]
      else:
        xs = [self._plot_right] * len(self.ts)

      self._draw_series(xs, self.accel_cmd, CMD_COLOR, 1.8)
      self._draw_series(xs, self.accel_out, OUT_COLOR, 1.8)
      self._draw_series(xs, self.a_ego, EGO_COLOR, 2.2)

    # 底部圖例與即時數值
    latest_vals = (self.last_a_ego, self.last_accel_cmd, self.last_accel_out)
    for (name, color, dot_rect, name_pos, val_pos), val in zip(self._legend_slots, latest_vals):
      rl.draw_rectangle_rec(dot_rect, color)
      rl.draw_text_ex(self._font_semi_bold, name, name_pos, self._legend_size, 0.0, LABEL_COLOR)
      rl.draw_text_ex(self._font_bold, f"{val:+.2f}", val_pos, self._legend_size, 0.0, VAL_TEXT_COLOR)
