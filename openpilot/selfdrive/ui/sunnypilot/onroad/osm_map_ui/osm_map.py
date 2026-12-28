import numpy as np
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.polygon import draw_polygon
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget


ROAD_PATH_HALF_WIDTH = 0.4  # m（道路中心線條半寬，避免遮蔽 modelV2 主路徑）
ROAD_PATH_COLOR = rl.Color(120, 250, 120, 200)

SIGN_RED = rl.Color(220, 38, 38, 255)
SIGN_WHITE = rl.Color(250, 250, 250, 255)
SIGN_BLACK = rl.Color(20, 20, 20, 255)
TL_BODY_COLOR = rl.Color(28, 30, 34, 240)
TL_BORDER_COLOR = rl.Color(180, 185, 195, 220)
TL_RED = rl.Color(239, 68, 68, 255)
TL_YELLOW = rl.Color(245, 158, 11, 255)
TL_GREEN = rl.Color(34, 197, 94, 255)
DIST_BG_COLOR = rl.Color(0, 0, 0, 155)

CAMERA_OFFSET = 200.0 if gui_app.big_ui() else 100.0
TRAFFIC_OFFSET = 200.0 if gui_app.big_ui() else 100.0

class OSM_Map_Renderer(Widget):
  def __init__(self, model_renderer):
    super().__init__()
    self.model_renderer = model_renderer
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)

    self._has_data = False
    self._road_path_raw = np.empty((0, 3), dtype=np.float32)

    self._tl_valid = False
    self._tl_dist = 0.0

    self._stop_valid = False
    self._stop_dist = 0.0

    self._cam_valid = False
    self._cam_dist = 0.0
    self._cam_speed_limit = 0.0

    self._vd_valid = False
    self._vd_dist = 0.0
    self._vd_speed = 0.0

  def map_to_screen(self, dRel: float, yRel: float, z: float = 0.0):
    try:
      return self.model_renderer._map_to_screen(dRel, yRel, z)
    except Exception:
      return None

  def map(self, x: float, y: float, z: float = 0.0):
    return self.map_to_screen(x, y, z + self.model_renderer._path_offset_z)

  def _update_state(self) -> None:
    sm = ui_state.sm
    if not sm.alive['liveMapDataSP'] or not sm.valid['liveMapDataSP']:
      self._has_data = False
      return

    live_map = sm['liveMapDataSP']
    self._has_data = True

    # 1. 更新 roadPath 3D 點（x 前正、y 左正，z 借 modelV2 貼合坡道）
    rp = live_map.roadPath
    lane = self.model_renderer._lane_lines[1].raw_points
    if rp.valid:
      pts = lane[lane[:, 0] <= rp.x[-1]].copy()
      pts[:, 1] = np.interp(pts[:, 0], rp.x, rp.y) + self.model_renderer._camera_offset - 1.5
      self._road_path_raw = pts

    # 2. 更新紅綠燈 / 停止牌 / 測速照相 / VD 車流狀態
    tl = live_map.trafficLightAhead
    self._tl_valid = bool(tl.valid)
    self._tl_dist = float(tl.distance)

    ss = live_map.stopSignAhead
    self._stop_valid = bool(ss.valid)
    self._stop_dist = float(ss.distance)

    sc = live_map.speedCameraAhead
    self._cam_valid = bool(sc.valid)
    self._cam_dist = float(sc.distance)
    # 有照相機沒速度資料, 自動降級使用道路限速
    self._cam_speed_limit = float(sc.speedLimit) if sc.valid and sc.speedLimit != 0 else float(live_map.speedLimit)

    vd = live_map.vdAhead
    self._vd_valid = bool(vd.valid)
    self._vd_dist = float(vd.distance)
    self._vd_speed = float(vd.speedMps * CV.MS_TO_KPH)

  @staticmethod
  def _scale_for_distance(dist_m: float) -> float:
    return float(np.interp(dist_m, [0, 100, 300], [2.0, 1.0, 1e-3]))

  @staticmethod
  def _draw_converter(dist_m: float) -> str:
    k = dist_m >= 1000.0
    dist = int(round(dist_m)) if not k else round(dist_m / 1000.0, 1)
    unit = "m" if not k else "km"
    return tr("dist {} {}").format(dist, unit)

  def _draw_distance_tag(self, right_x: float, bottom_y: float, dist_m: float, scale: float) -> None:
    """於圖示右下角繪製剩餘距離標籤（m）。"""
    label = self._draw_converter(dist_m)
    font_size = max(2.0, 16.0 * scale)
    ts = measure_text_cached(self._font_semi_bold, label, font_size)
    pad_x, pad_y = 5.0 * scale, 2.0 * scale
    bg_w = ts.x + pad_x * 2.0
    bg_h = ts.y + pad_y * 2.0
    bg = rl.Rectangle(right_x - bg_w, bottom_y - bg_h, bg_w, bg_h)
    rl.draw_rectangle_rounded(bg, 0.4, 6, DIST_BG_COLOR)
    rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(bg.x + pad_x, bg.y + pad_y), font_size, 0, SIGN_WHITE)

  def _draw_red_circle_sign(self, cx: float, cy: float, radius: float, text: str, dist_m: float, scale: float) -> None:
    """繪製紅圈白底黑字圓形標誌（用於 STOP 與測速限速）。"""
    ring_w = max(3.5, radius * 0.19)
    rl.draw_circle(int(cx), int(cy), radius, SIGN_WHITE)
    rl.draw_ring(rl.Vector2(cx, cy), radius - ring_w, radius, 0.0, 360.0, 36, SIGN_RED)

    font_ratio = 0.56 if len(text) <= 2 else (0.48 if len(text) == 3 else 0.40)
    font_size = max(16.0, radius * 2.0 * font_ratio)
    ts = measure_text_cached(self._font_bold, text, font_size)
    rl.draw_text_ex(self._font_bold, text, rl.Vector2(cx - ts.x / 2.0, cy - ts.y / 2.0), font_size, 0, SIGN_BLACK)
    self._draw_distance_tag(cx + radius + 6.0 * scale, cy + radius + 4.0 * scale, dist_m, scale)

  def _draw_vd_card(self, rect: rl.Rectangle, speed: float, dist_m: float) -> None:
    card_width = 200
    card_height = 204
    card_x = rect.x + 40 + (200 - card_width) // 2
    card_y = rect.y + 280
    bg_rect = rl.Rectangle(card_x, card_y, card_width, card_height)

    rl.draw_rectangle_rounded(bg_rect, 0.35, 10, rl.Color(0, 0, 0, 166))
    rl.draw_rectangle_rounded_lines_ex(bg_rect, 0.35, 10, 6, rl.Color(255, 255, 255, 75))

    text_max = tr("FLOW")
    text_max_width = measure_text_cached(self._font_semi_bold, text_max, 40).x
    rl.draw_text_ex(self._font_semi_bold, text_max,
                    rl.Vector2(bg_rect.x + (bg_rect.width - text_max_width) / 2, bg_rect.y),
                    40, 0, rl.Color(255, 255, 255, 255))

    text_speed = tr(f'{round(speed)}')
    text_speed_measure = measure_text_cached(self._font_bold, text_speed, 80)
    rl.draw_text_ex(self._font_bold, text_speed,
                    rl.Vector2(bg_rect.x + (bg_rect.width - text_speed_measure.x) / 2,
                               bg_rect.y + (bg_rect.height - text_speed_measure.y) / 2),
                    80, 0, rl.Color(255, 255, 255, 255))

    text_dist = self._draw_converter(dist_m)
    text_dist_measure = measure_text_cached(self._font_semi_bold, text_dist, 40)
    rl.draw_text_ex(self._font_semi_bold, text_dist,
                    rl.Vector2(bg_rect.x - 10 + (bg_rect.width - text_dist_measure.x),
                               bg_rect.y + bg_rect.height - text_dist_measure.y),
                    40, 0, rl.Color(255, 255, 255, 255))

  def _render(self, rect: rl.Rectangle) -> None:
    if not self._has_data or not ui_state.received_since_started("extrinsicsCalibration"):
      return

    if self._vd_valid:
      self._draw_vd_card(rect, self._vd_speed, self._vd_dist)

    self._road_path_render(rect)

    markers = []
    if self._cam_valid:
      markers.append((self._cam_dist, self._speed_camera_render))
    if self._tl_valid:
      markers.append((self._tl_dist, self.trafficLight_render))
    if self._stop_valid:
      markers.append((self._stop_dist, self.trafficStop_render))

    markers.sort(key=lambda item: item[0], reverse=True)
    for _, draw_fn in markers:
      draw_fn()

  def _road_path_render(self, rect: rl.Rectangle) -> None:
    """繪製 liveMapDataSP.roadPath 道路中心線條。"""
    pts = self._road_path_raw
    if pts.shape[0] < 2:
      return

    poly = self.model_renderer._map_line_to_polygon(
      pts, ROAD_PATH_HALF_WIDTH, self.model_renderer._path_offset_z,
      len(pts) - 1, float(pts[-1, 0]), allow_invert=False,
    )
    if poly.size:
      draw_polygon(rect, poly, ROAD_PATH_COLOR)

  def _speed_camera_render(self) -> None:
    """測速照相：紅圈白底黑字圓圈，顯示速限數字。"""
    pt = self.map(self._cam_dist, 0)
    if pt is None:
      return

    cx, cy = pt
    scale = self._scale_for_distance(self._cam_dist)
    radius = 60.0 * scale

    if self._cam_speed_limit > 0.0:
      conv = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
      label = str(int(round(self._cam_speed_limit * conv)))
    else:
      label = "CAM"

    self._draw_red_circle_sign(cx + CAMERA_OFFSET, cy, radius, label, self._cam_dist, scale)

  def trafficLight_render(self) -> None:
    """紅綠燈：直立三燈號外殼圖案。"""
    pt = self.map(self._tl_dist, 0)
    if pt is None:
      return

    cx, cy = pt
    scale = self._scale_for_distance(self._tl_dist)
    w = 50.0 * scale
    h = 120.0 * scale
    body = rl.Rectangle(cx - w / 2.0 - TRAFFIC_OFFSET, cy - h / 2.0 - 100, w, h)

    rl.draw_rectangle_rounded(body, 0.38, 8, TL_BODY_COLOR)
    rl.draw_rectangle_rounded_lines_ex(body, 0.38, 8, max(2.0, 2.2 * scale), TL_BORDER_COLOR)
    x, y = body.x + body.width / 2.0, body.y + body.height / 2.0
    light_r = 16.0 * scale
    gap = 36.0 * scale
    rl.draw_circle(int(x), int(y - gap), light_r, TL_RED)
    rl.draw_circle(int(x), int(y), light_r, TL_YELLOW)
    rl.draw_circle(int(x), int(y + gap), light_r, TL_GREEN)

    self._draw_distance_tag(body.x + body.width + body.width / 2.0, body.y + body.height + body.height / 8.0, self._tl_dist, scale)

  def trafficStop_render(self) -> None:
    """停止牌：紅圈白底黑字圓圈，顯示 STOP。"""
    pt = self.map(self._stop_dist, 0)
    if pt is None:
      return

    cx, cy = pt
    scale = self._scale_for_distance(self._stop_dist)
    radius = 60.0 * scale
    self._draw_red_circle_sign(cx, cy, radius, "STOP", self._stop_dist, scale)
