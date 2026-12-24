import numpy as np
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.polygon import draw_polygon
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget


ROAD_PATH_HALF_WIDTH = 0.22  # m（道路中心線條半寬，避免遮蔽 modelV2 主路徑）
ROAD_PATH_COLOR = rl.Color(0, 195, 255, 170)

SIGN_RED = rl.Color(220, 38, 38, 255)
SIGN_WHITE = rl.Color(250, 250, 250, 255)
SIGN_BLACK = rl.Color(20, 20, 20, 255)
TL_BODY_COLOR = rl.Color(28, 30, 34, 240)
TL_BORDER_COLOR = rl.Color(180, 185, 195, 220)
TL_RED = rl.Color(239, 68, 68, 255)
TL_YELLOW = rl.Color(245, 158, 11, 255)
TL_GREEN = rl.Color(34, 197, 94, 255)
DIST_BG_COLOR = rl.Color(0, 0, 0, 155)


class OSM_Map_Renderer(Widget):
  def __init__(self, model_renderer):
    super().__init__()
    # 儲存傳入的 model_renderer，用於將 3D 車體座標與道路線條投影至 2D 螢幕座標
    self.model_renderer = model_renderer
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)

    # 快取當前幀 liveMapDataSP 狀態
    self._has_data = False
    self._road_path_raw = np.empty((0, 3), dtype=np.float32)
    self._road_path_s = np.empty((0,), dtype=np.float32)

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
    offset = self.model_renderer._path_offset_z
    return self.map_to_screen(x, y, z + offset)

  def _update_state(self) -> None:
    sm = ui_state.sm
    if not sm.alive['liveMapDataSP'] or not sm.valid['liveMapDataSP']:
      self._has_data = False
      return

    live_map = sm['liveMapDataSP']
    self._has_data = True

    # 1. 更新 roadPath 3D 點（x 前正、y 左正，與 modelV2.position 同座標系）
    rp = live_map.roadPath
    n_pts = min(len(rp.x), len(rp.y), len(rp.c), len(rp.t))
    if rp.valid and n_pts > 0:
      # pycapnp _DynamicListReader 不支援切片 [:n_pts]，需先轉為 numpy 陣列再切片
      rp_x = np.asarray(rp.x, dtype=np.float32)[:n_pts]
      rp_y = np.asarray(rp.y, dtype=np.float32)[:n_pts] + float(self.model_renderer._camera_offset)

      # 若有 modelV2 高度資訊，依 x 線性內插 z，使道路線條在坡道上貼合路面
      rp_z = np.zeros(n_pts, dtype=np.float32)
      if sm.valid['modelV2'] and sm.alive['modelV2']:
        m_pts = self.model_renderer._path.raw_points
        if m_pts.shape[0] > 1:
          rp_z = np.interp(rp_x, m_pts[:, 0], m_pts[:, 2]).astype(np.float32)

      # roadPath 第 0 格為車身後方 -10m；UI 僅取前方 (>= 0m) 計算弧長
      fwd_mask = rp_x >= 0.0
      fx, fy, fz = rp_x[fwd_mask], rp_y[fwd_mask], rp_z[fwd_mask]
      if fx.size > 0:
        self._road_path_raw = np.column_stack((fx, fy, fz)).astype(np.float32)
        if fx.size > 1:
          seg_d = np.hypot(np.diff(fx), np.diff(fy))
          self._road_path_s = np.concatenate(([0.0], np.cumsum(seg_d))).astype(np.float32)
        else:
          self._road_path_s = np.array([float(fx[0])], dtype=np.float32)
      else:
        self._road_path_raw = np.empty((0, 3), dtype=np.float32)
        self._road_path_s = np.empty((0,), dtype=np.float32)
    else:
      self._road_path_raw = np.empty((0, 3), dtype=np.float32)
      self._road_path_s = np.empty((0,), dtype=np.float32)

    # 2. 更新紅綠燈 / 停止牌 / 測速照相狀態
    tl = live_map.trafficLightAhead
    self._tl_valid = bool(tl.valid)
    self._tl_dist = float(tl.distance)

    ss = live_map.stopSignAhead
    self._stop_valid = bool(ss.valid)
    self._stop_dist = float(ss.distance)

    sc = live_map.speedCameraAhead
    self._cam_valid = bool(sc.valid)
    self._cam_dist = float(sc.distance)
    self._cam_speed_limit = float(sc.speedLimit)

    vd = live_map.vdAhead
    self._vd_valid = bool(vd.valid)
    self._vd_dist = float(vd.distance)
    self._vd_speed = float(vd.speedMps)


  @staticmethod
  def _scale_for_distance(dist_m: float) -> float:
    return float(np.interp(dist_m, [0, 500], [2.0, 0.1]))

  def _draw_distance_tag(self, right_x: float, bottom_y: float, dist_m: float, scale: float) -> None:
    """於圖示右下角繪製剩餘距離標籤（m）。"""
    label = f"{int(round(dist_m))}m"
    font_size = max(15.0, 19.0 * scale)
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

    # 依文字長度自動調整字級，確保 STOP 或三位數速限都能居中塞進白底內
    font_ratio = 0.56 if len(text) <= 2 else (0.48 if len(text) == 3 else 0.40)
    font_size = max(16.0, radius * 2.0 * font_ratio)
    ts = measure_text_cached(self._font_bold, text, font_size)
    rl.draw_text_ex(self._font_bold, text, rl.Vector2(cx - ts.x / 2.0, cy - ts.y / 2.0), font_size, 0, SIGN_BLACK)
    self._draw_distance_tag(cx + radius + 6.0 * scale, cy + radius + 4.0 * scale, dist_m, scale)

  def _draw_vd_card(self,rect: rl.Rectangle, speed: str, dist_m: float):
    # 1. 定義固定尺寸與卡片位置
    card_width = 200   # 固定卡片寬度（可依 UI 比例調整）
    card_height = 204  # 固定卡片高度（可依 UI 比例調整）

    # 水平置中於畫面 rect，Y 軸定位在目前速度下方
    card_x = rect.x + 40 + (200 - card_width) // 2
    card_y = rect.y + 280
    bg_rect = rl.Rectangle(card_x, card_y, card_width, card_height)

    rl.draw_rectangle_rounded(bg_rect, 0.35, 10, rl.Color(0, 0, 0, 166))
    rl.draw_rectangle_rounded_lines_ex(bg_rect, 0.35, 10, 6, rl.Color(255, 255, 255, 75))

    text_max = tr("MAX")
    text_max_width = measure_text_cached(self._font_semi_bold, text_max, 60).x
    rl.draw_text_ex(self._font_semi_bold, text_max,
                    rl.Vector2(bg_rect.x + (bg_rect.width - text_max_width) / 2, bg_rect.y),
                    60, 0, rl.Color(255, 255, 255, 255))

    text_speed = tr(f'{round(speed)}')
    text_speed_measure = measure_text_cached(self._font_bold, text_speed, 80)
    text_speed_width = text_speed_measure.x
    text_speed_height = text_speed_measure.y
    rl.draw_text_ex(self._font_bold, text_speed,
                    rl.Vector2(bg_rect.x + (bg_rect.width - text_speed_width) / 2, bg_rect.y + 10 + (bg_rect.height - text_speed_height) / 2),
                    80, 0, rl.Color(255, 255, 255, 255))

    text_dist = tr(f'{round(dist_m)}m')
    text_dist_measure = measure_text_cached(self._font_semi_bold, text_dist, 40)
    text_dist_width = text_dist_measure.x
    text_dist_height = text_dist_measure.y
    rl.draw_text_ex(self._font_semi_bold, text_dist,
                    rl.Vector2(bg_rect.x - 10 + (bg_rect.width - text_dist_width), bg_rect.y + bg_rect.height - text_dist_height),
                    40, 0, rl.Color(255, 255, 255, 255))


  def _render(self, rect: rl.Rectangle) -> None:
    if not self._has_data or not ui_state.received_since_started("extrinsicsCalibration"):
      return

    # 繪製VD動態車速
    if self._vd_valid:
      self._draw_vd_card(rect, self._vd_speed, self._vd_dist)

    # 繪製道路線條（最底層）
    self._road_path_render(rect)

    # 依距離由遠到近繪製路標圖示，近處優先覆蓋遠處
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
    """繪製 liveMapDataSP.roadPath 道路中心線條（0..200m）。"""
    pts = self._road_path_raw
    if pts.shape[0] < 2:
      return

    max_idx = self.model_renderer._get_path_length_idx(pts[:, 0], pts[-1, 0])
    poly = self.model_renderer._map_line_to_polygon(pts, ROAD_PATH_HALF_WIDTH, self.model_renderer._path_offset_z, max_idx, pts[-1, 0], allow_invert=False)
    if poly.size > 0:
      draw_polygon(rect, poly, ROAD_PATH_COLOR)
      return

    # 若多邊形投影因畫面裁剪為空，改以折線逐段投影繪製
    prev_pt = None
    for p in pts:
      if p[0] < 0.0:
        continue
      cur_pt = self.map(float(p[0]), float(p[1]), float(p[2]))
      if prev_pt is not None and cur_pt is not None:
        rl.draw_line_ex(rl.Vector2(prev_pt[0], prev_pt[1]), rl.Vector2(cur_pt[0], cur_pt[1]), 4.0, ROAD_PATH_COLOR)
      prev_pt = cur_pt

  def _speed_camera_render(self) -> None:
    """測速照相：紅圈白底黑字圓圈，顯示速限數字。"""
    pt = self.map(self._cam_dist, 0)
    if pt is None:
      return

    cx, cy = pt[0], pt[1]
    scale = self._scale_for_distance(self._cam_dist)
    radius = 30.0 * scale

    if self._cam_speed_limit > 0.0:
      conv = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
      label = str(int(round(self._cam_speed_limit * conv)))
    else:
      label = "CAM"

    self._draw_red_circle_sign(cx, cy, radius, label, self._cam_dist, scale)

  def trafficLight_render(self) -> None:
    """紅綠燈：直立三燈號外殼圖案。"""
    pt = self.map(self._tl_dist, 0)
    if pt is None:
      return

    cx, cy = pt[0], pt[1]
    scale = self._scale_for_distance(self._tl_dist)
    w = 50.0 * scale
    h = 120.0 * scale
    body = rl.Rectangle(cx - w / 2.0, cy - h / 2.0, w, h)

    rl.draw_rectangle_rounded(body, 0.38, 8, TL_BODY_COLOR)
    rl.draw_rectangle_rounded_lines_ex(body, 0.38, 8, max(2.0, 2.2 * scale), TL_BORDER_COLOR)

    light_r = 16.0 * scale
    gap = 36.0 * scale
    rl.draw_circle(int(cx), int(cy - gap), light_r, TL_RED)
    rl.draw_circle(int(cx), int(cy), light_r, TL_YELLOW)
    rl.draw_circle(int(cx), int(cy + gap), light_r, TL_GREEN)

    self._draw_distance_tag(cx + w / 2.0 + 8.0 * scale, cy + h / 2.0 + 4.0 * scale, self._tl_dist, scale)

  def trafficStop_render(self) -> None:
    """停止牌：紅圈白底黑字圓圈，顯示 STOP。"""
    pt = self.map(self._stop_dist, 0)
    if pt is None:
      return

    cx, cy = pt
    scale = self._scale_for_distance(self._stop_dist)
    radius = 30.0 * scale
    self._draw_red_circle_sign(cx, cy, radius, "STOP", self._stop_dist, scale)
