import numpy as np
import raylib_nb as rl
from openpilot.system.ui.lib.application import gui_app, ASSETS_DIR
from openpilot.system.ui.lib.polygon import draw_polygon, Gradient
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ui.ui_state import ui_state


# ==============================================================================
# 全域參數設定：3D 軌跡加減速變色、car.png 真實 3D 投影縮放與外擴輪廓光暈
# ==============================================================================

# 軌跡加減速變色參數（直接讀取模型原生 lead.a，極簡 RGB 線性過渡：減速紅 ↔ 定速白 ↔ 加速綠）
ACCEL_DECEL_LIMIT = -1.5              # m/s²，達此減速度時顯示純紅色 (255, 0, 0)
ACCEL_ACCEL_LIMIT = 1.5               # m/s²，達此加速度時顯示純綠色 (0, 255, 0)
TRAJECTORY_ALPHA_START = 0.55         # 軌跡起點（近端）的透明度比例
TRAJECTORY_ALPHA_END = 0.0            # 軌跡終點（遠端）的淡出透明度比例（全透明）

# car.png 貼圖載入與真實 3D 透視縮放參數（軌跡帶與 car.png 共用車寬與像素夾限，確保同步縮放）
CAR_ICON_PATH = 'icons_mici/longitudinal/car.png'
CAR_TEXTURE_SIZE = 128                # gui_app.texture() 載入貼圖的基礎解析度 (SIZE x SIZE)
CAR_REAL_WIDTH_M = 1.8                # 車輛實際參考寬度（單位：公尺；同時作為軌跡帶與圖示的 3D 投影寬度基準）
CAR_ICON_MIN_PX = 36                  # car.png 與軌跡帶共用的最小螢幕像素寬度
CAR_ICON_MAX_PX = 280                 # car.png 與軌跡帶共用的最大螢幕像素寬度
TRAJECTORY_WIDTH_RATIO = 1.0          # 軌跡帶相對 car.png 寬度的微調倍率（若 car.png 兩側有透明留白可調小，例如 0.85）

# 外擴輪廓光暈參數（純白車體 + 依信心度著色的外發光描邊）
CAR_GLOW_PAD_PX = 14                  # 光暈紋理四周外擴留白像素（須大於總模糊半徑，避免光暈在邊界被硬切）
CAR_GLOW_BLUR_RADIUS = 4              # 單次盒式模糊半徑（執行 3 次逼近高斯外擴，總擴散約 12px）
CAR_GLOW_BLUR_PASSES = 3              # 盒式模糊次數（次數越多光暈越柔順）
CAR_GLOW_STRENGTH = 2.4               # 輪廓外緣發光強度倍率（讓緊貼車身外緣的信心度光暈清晰鮮明）
CAR_GLOW_ALPHA = 200                  # 外擴輪廓光暈透明度 (0 ~ 255)


class VisualUiRenderer(Widget):
  """
  VisualUiRenderer 專門負責視覺模型 (ModelV2) 相關的前車軌跡 UI 渲染。
  功能特色：
  1. 使用 for 迴圈遍歷所有前車目標 (leadsV3)，不做空間去重以呈現模型真實輸出數據。
  2. 僅在 sm.updated['modelV2'] 時直接複製一份 LeadDataV3 資料，避免高幀率渲染下資料被清空造成畫面閃爍。
  3. 完全直出模型原始 (x, y) 座標，不額外細分插值；以車寬 (CAR_REAL_WIDTH_M) 並對齊 model_renderer
     路面高度 z 與相機偏移 _camera_offset，透過 _map_line_to_polygon() 單次矩陣投影成 3D 軌跡帶。
  4. 統一以相機投影矩陣計算 car.png 與軌跡帶寬度並同步套用 [CAR_ICON_MIN_PX, CAR_ICON_MAX_PX] 夾限，
     確保任意距離下軌跡寬度皆與 car.png 精準同步縮放。
  5. 直接讀取模型原生加速度 lead.a 做極簡 RGB 加減速變色（減速紅／定速白／加速綠），並向遠端平滑淡出。
  6. 以 probTime 對齊實際時間軸 t 求得標記座標，以底部中心貼地繪製純白 car.png，
     並於車身後方精準貼合依信心度漸變色 (紅 -> 黃 -> 綠) 著色的外擴輪廓光暈。
  """

  def __init__(self, model_renderer):
    super().__init__()
    # 儲存傳入的 model_renderer，用於後續將 3D 座標與軌跡多邊形轉換為 2D 螢幕座標
    self.model_renderer = model_renderer

    # 載入純白 car.png 貼圖與外擴輪廓光暈貼圖（同時記錄四周外擴比例以確保渲染時像素級精準對齊）
    self._txt_car: rl.Texture = gui_app.texture(CAR_ICON_PATH, CAR_TEXTURE_SIZE, CAR_TEXTURE_SIZE)
    self.car_highlight, self._glow_pad_ratio_x, self._glow_pad_ratio_y = self._glow_highlight_texture(
      CAR_ICON_PATH, CAR_TEXTURE_SIZE
    )

    # 初始化儲存多個前車資料的清單（僅在 modelV2 更新時直接複製刷新）
    self.leads_list: list[object] = []

  @staticmethod
  def _box_blur_2d(arr: np.ndarray, radius: int) -> np.ndarray:
    """
    對二維浮點陣列執行一次可分離盒式模糊（水平 + 垂直），
    透過累積和 (cumsum) 以 O(N) 時間複雜度平滑外擴輪廓 Alpha 遮罩。
    """
    if radius <= 0:
      return arr
    k = 2 * radius + 1

    # 水平方向滑動視窗平均
    pad_h = np.pad(arr, ((0, 0), (radius, radius)), mode='constant')
    cs_h = np.concatenate(
      (np.zeros((arr.shape[0], 1), dtype=np.float32), np.cumsum(pad_h, axis=1, dtype=np.float32)),
      axis=1,
    )
    blur_h = (cs_h[:, k:] - cs_h[:, :-k]) / float(k)

    # 垂直方向滑動視窗平均
    pad_v = np.pad(blur_h, ((radius, radius), (0, 0)), mode='constant')
    cs_v = np.concatenate(
      (np.zeros((1, arr.shape[1]), dtype=np.float32), np.cumsum(pad_v, axis=0, dtype=np.float32)),
      axis=0,
    )
    return (cs_v[k:, :] - cs_v[:-k, :]) / float(k)

  def _glow_highlight_texture(self, asset: str, size: int) -> tuple[rl.Texture, float, float]:
    """
    載入原始圖示並對其 Alpha 遮罩執行四周外擴留白與多回合模糊，建立真正的外擴輪廓光暈貼圖 (Outer Glow)，
    使發光集中在純白車身輪廓外緣並向外平滑淡出，同時回傳外擴留白相對原圖寬高的比例以利精準對齊。
    """
    # 載入原始圖示並擷取 Alpha 通道作為外擴輪廓基底
    image = gui_app._load_image_from_path(str(ASSETS_DIR / asset), size, size)
    w, h = image.width, image.height
    alpha = np.frombuffer(image.to_bytes(w * h * 4), dtype=np.uint8).reshape(h, w, 4)[..., 3].astype(np.float32) / 255.0
    rl.unload_image(image)

    # 在四周補上外擴留白像素，確保輪廓光暈向外柔化淡出時不會在貼圖邊緣被截斷
    pad = CAR_GLOW_PAD_PX
    glow = np.pad(alpha, ((pad, pad), (pad, pad)), mode='constant', constant_values=0.0)
    for _ in range(CAR_GLOW_BLUR_PASSES):
      glow = self._box_blur_2d(glow, CAR_GLOW_BLUR_RADIUS)

    # 強化緊貼車身外緣的輪廓亮度，建立純白基底 RGBA 紋理（渲染時再依信心度動態染色）
    th, tw = glow.shape
    rgba = np.full((th, tw, 4), 255, dtype=np.uint8)
    rgba[..., 3] = np.clip(glow * CAR_GLOW_STRENGTH * 255.0, 0.0, 255.0).astype(np.uint8)

    # 將 NumPy RGBA 緩衝區上傳至 GPU 建立雙線性過濾紋理
    texture = rl.load_texture_from_image(rl.Image(None, tw, th, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8))
    rl.update_texture(texture, np.ascontiguousarray(rgba))
    rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    texture.width, texture.height = tw, th

    return texture, float(pad) / float(w), float(pad) / float(h)

  def _get_road_z(self, x_vals: np.ndarray) -> np.ndarray:
    """
    參照 model_renderer._update_leads()：依縱向距離 x 從本車路徑 _path.raw_points
    插值取得實際路面高度 z，確保軌跡帶與 car.png 完整貼合坡度起伏。
    """
    path_pts = self.model_renderer._path.raw_points
    if path_pts.shape[0] >= 2:
      return np.interp(x_vals, path_pts[:, 0], path_pts[:, 2]).astype(np.float32)
    if path_pts.shape[0] == 1:
      return np.full(x_vals.shape, float(path_pts[0, 2]), dtype=np.float32)
    return np.zeros(x_vals.shape, dtype=np.float32)

  def _project_width_px(self, x: float, y_cam: float, z_total: float, width_m: float) -> float:
    """
    直接使用 model_renderer._car_space_transform 投影 (x, y_cam ± width_m / 2, z_total)，
    求得該 3D 位置在螢幕上的真實像素寬度，與 _map_line_to_polygon() 保持完全相同的透視基準。
    """
    half_w = width_m / 2.0
    transform = self.model_renderer._car_space_transform
    left_proj = transform @ np.array([x, y_cam - half_w, z_total], dtype=np.float32)
    right_proj = transform @ np.array([x, y_cam + half_w, z_total], dtype=np.float32)

    if abs(left_proj[2]) < 1e-6 or abs(right_proj[2]) < 1e-6:
      return float(CAR_ICON_MIN_PX)

    left_screen = left_proj[:2] / left_proj[2]
    right_screen = right_proj[:2] / right_proj[2]
    return float(np.linalg.norm(right_screen - left_screen))

  @staticmethod
  def _accel_to_color(accel: float, alpha: float) -> rl.Color:
    """
    極簡 RGB 加減速變色（直接由模型原生 lead.a 轉換）：
      - accel < 0（減速）：由白色 (255, 255, 255) 線性漸變至紅色 (255, 0, 0)
      - accel = 0（定速）：柔和白色 (255, 255, 255)
      - accel > 0（加速）：由白色 (255, 255, 255) 線性漸變至綠色 (0, 255, 0)
    """
    if accel < 0.0:
      ratio = min(1.0, abs(accel) / abs(ACCEL_DECEL_LIMIT))
      r = 255
      g = int(255 * (1.0 - ratio))
      b = int(255 * (1.0 - ratio))
    elif accel > 0.0:
      ratio = min(1.0, accel / ACCEL_ACCEL_LIMIT)
      r = int(255 * (1.0 - ratio))
      g = 255
      b = int(255 * (1.0 - ratio))
    else:
      r, g, b = 255, 255, 255

    a = int(max(0, min(255, alpha * 255.0)))
    return rl.Color(r, g, b, a)

  @staticmethod
  def _get_confidence_rgb(prob: float) -> tuple[int, int, int]:
    """
    顏色漸變計算 (50%以上綠色，30~50%黃漸變到綠，30%以下紅漸變到黃)，
    專門套用於純白車身背後的外擴輪廓光暈。
    """
    if prob >= 0.5:
      return 0, 255, 0  # 信心度 ≥ 50%：純綠色
    if prob >= 0.3:
      # 信心度在 30% ~ 50% 之間：由黃色 (255, 255, 0) 漸變到綠色 (0, 255, 0)
      ratio = (prob - 0.3) / 0.2
      return int(255 * (1.0 - ratio)), 255, 0
    # 信心度小於 30%：由紅色 (255, 0, 0) 漸變到黃色 (255, 255, 0)
    ratio = prob / 0.3
    return 255, int(255 * ratio), 0

  def _update_state(self) -> None:
    """
    更新狀態函式：每個影格都會被呼叫，僅在 modelV2 資料有更新時直接複製一份前車資料，
    不做空間去重與逾時清空，確保高幀率渲染流暢不閃爍且完整呈現模型固定輸出數據。
    """
    sm = ui_state.sm

    # 確保 modelV2 資料有更新時才覆寫清單，避免未更新影格被清空造成畫面閃爍
    if sm.updated['modelV2']:
      model_data = sm['modelV2']
      self.leads_list = [lead.as_builder() for lead in model_data.leadsV3]

  def _draw_trajectory_ribbon(
    self,
    rect: rl.Rectangle,
    x_arr: np.ndarray,
    y_arr: np.ndarray,
    a_arr: np.ndarray,
    offset_z: float,
    camera_offset: float,
  ) -> None:
    """
    完全直出模型原始 (x, y) 座標，以車寬 (CAR_REAL_WIDTH_M / 2) 呼叫 model_renderer._map_line_to_polygon()
    單次向量化投影成路面透視多邊形，並同步套用與 car.png 相同的像素寬度夾限與微調倍率，
    再直接依據原生 lead.a 繪製加減速漸變且向遠端淡出的軌跡帶。
    """
    num_pts = len(x_arr)
    if num_pts < 2 or rect.height <= 0.0:
      return

    # 補齊相機橫向偏移與實際路面高度 z，使前車預測路徑與 model_renderer 本車路徑完全貼合
    road_z = self._get_road_z(x_arr)
    line_3d = np.column_stack((x_arr, y_arr + camera_offset, road_z)).astype(np.float32)
    max_idx = num_pts - 1
    max_distance = float(x_arr[-1])
    half_width = CAR_REAL_WIDTH_M / 2.0

    try:
      # 借用 model_renderer 的向量化投影，直接以車寬展開並完成螢幕裁切與防反轉
      poly_pts = self.model_renderer._map_line_to_polygon(
        line_3d, half_width, offset_z, max_idx, max_distance, allow_invert=False
      )
    except Exception:
      return

    # 多邊形至少需包含左右各 2 點（共 4 個頂點）才能構成有效面片
    if poly_pts.shape[0] < 4:
      return

    # poly_pts 前半段為左邊緣螢幕座標（由近到遠），後半段為右邊緣螢幕座標（由遠到近）
    half_len = poly_pts.shape[0] // 2
    left_pts = poly_pts[:half_len]
    right_pts = poly_pts[half_len:][::-1]

    # 方案 1：對每個投影斷面套用與 car.png 相同的像素寬度夾限與倍率，再以中心點對稱展開
    centers = 0.5 * (left_pts + right_pts)
    half_vecs = 0.5 * (right_pts - left_pts)
    raw_widths = np.linalg.norm(right_pts - left_pts, axis=1)
    target_widths = np.clip(raw_widths, CAR_ICON_MIN_PX, CAR_ICON_MAX_PX) * TRAJECTORY_WIDTH_RATIO
    scales = np.where(raw_widths > 1e-6, target_widths / raw_widths, 1.0)
    scaled_left = centers - half_vecs * scales[:, None]
    scaled_right = centers + half_vecs * scales[:, None]
    poly_pts = np.vstack((scaled_left, scaled_right[::-1])).astype(np.float32)

    x_start = float(x_arr[0])
    x_span = float(x_arr[-1] - x_arr[0])

    segment_colors: list[rl.Color] = []
    gradient_stops: list[float] = []

    for i in range(half_len):
      track_y = float(poly_pts[i, 1])
      if track_y < rect.y or track_y > (rect.y + rect.height):
        continue

      # 參照 model_renderer._update_path_gradient()：將螢幕 Y 轉換為 Gradient 垂直正規化位置 (0=底, 1=頂)
      lin_grad_point = 1.0 - (track_y - rect.y) / rect.height

      # Gradient 的 stops 必須嚴格遞增，跳過重疊或回折的垂直座標點
      if gradient_stops and lin_grad_point <= gradient_stops[-1] + 1e-4:
        continue

      # 對應回原始資料索引（若所有點皆在裁切框內則 1:1 對應，若有部分被裁切則按比例對齊）
      src_idx = i if half_len == num_pts else min(num_pts - 1, int(round(i * (num_pts - 1) / max(1, half_len - 1))))

      # 依縱向距離比例線性淡出遠端軌跡（近端顯色 → 遠端全透明）
      if abs(x_span) > 1e-3:
        dist_norm = float(np.clip((x_arr[src_idx] - x_start) / x_span, 0.0, 1.0))
      else:
        dist_norm = float(src_idx) / max(1, num_pts - 1)
      alpha = TRAJECTORY_ALPHA_START + (TRAJECTORY_ALPHA_END - TRAJECTORY_ALPHA_START) * dist_norm

      # 直接取用該點原生加速度 lead.a 進行 RGB 加減速變色
      accel_val = float(a_arr[min(src_idx, len(a_arr) - 1)]) if len(a_arr) > 0 else 0.0
      gradient_stops.append(lin_grad_point)
      segment_colors.append(self._accel_to_color(accel_val, alpha))

    # 至少有 2 個有效漸變停駐點時使用著色器漸變多邊形繪製；不足 2 點時退回單色多邊形防止異常
    if len(gradient_stops) >= 2:
      path_grad = Gradient(
        start=(0.0, 1.0),  # 畫面底部（近端）
        end=(0.0, 0.0),    # 畫面頂部（遠端）
        colors=segment_colors,
        stops=gradient_stops,
      )
      draw_polygon(rect, poly_pts, gradient=path_grad)
    else:
      accel_0 = float(a_arr[0]) if len(a_arr) > 0 else 0.0
      draw_polygon(rect, poly_pts, self._accel_to_color(accel_0, TRAJECTORY_ALPHA_START))

  def _draw_car_marker(
    self,
    mark_x: float,
    mark_y: float,
    base_rgb: tuple[int, int, int],
    offset_z: float,
    camera_offset: float,
  ) -> None:
    """
    於 probTime 對齊實際時間軸 t 求得的 (mark_x, mark_y) 處，以真實 3D 矩陣投影計算車寬並同步夾限，
    以底部中心貼地繪製「純白車體 + 信心度外擴輪廓光暈」（不含接地點圓暈與任何文字）。
    """
    mark_z = float(self._get_road_z(np.array([mark_x], dtype=np.float32))[0])
    y_cam = mark_y + camera_offset
    z_total = mark_z + offset_z

    try:
      # 呼叫底層的 _map_to_screen 將時間標記處的 3D 座標映射至 2D 螢幕上（含相機偏移與路面高度）
      screen_pt = self.model_renderer._map_to_screen(mark_x, y_cam, z_total)
    except Exception:
      return

    # 若投影結果為空，跳過繪製
    if screen_pt is None:
      return

    # 取得轉換後的螢幕 X, Y 像素座標（車輛底部中心貼地錨點）
    sx = float(screen_pt[0])
    sy = float(screen_pt[1])

    # 方案 1：改以真實 3D 投影矩陣計算車寬像素並套用共用夾限，與軌跡帶寬度完全同步
    raw_icon_w = self._project_width_px(mark_x, y_cam, z_total, CAR_REAL_WIDTH_M)
    icon_w = float(np.clip(raw_icon_w, CAR_ICON_MIN_PX, CAR_ICON_MAX_PX))
    icon_h = icon_w * (float(self._txt_car.height) / float(self._txt_car.width))

    # 底部中心對齊路面錨點 (sx, sy)
    draw_x = sx - (icon_w / 2.0)
    draw_y = sy - icon_h

    r, g, b = base_rgb

    # =========================================================
    # 繪製信心度外擴輪廓光暈層（依外擴留白比例精準對齊白車邊界）
    # =========================================================
    pad_x = icon_w * self._glow_pad_ratio_x
    pad_y = icon_h * self._glow_pad_ratio_y
    glow_src = rl.Rectangle(0.0, 0.0, float(self.car_highlight.width), float(self.car_highlight.height))
    glow_dst = rl.Rectangle(draw_x - pad_x, draw_y - pad_y, icon_w + 2.0 * pad_x, icon_h + 2.0 * pad_y)
    rl.draw_texture_pro(
      self.car_highlight,
      glow_src,
      glow_dst,
      rl.Vector2(0.0, 0.0),
      0.0,
      rl.Color(r, g, b, CAR_GLOW_ALPHA),
    )

    # =========================================================
    # 繪製純白車體 car.png（覆蓋於輪廓光暈之上，保持車身細節清晰立體）
    # =========================================================
    car_src = rl.Rectangle(0.0, 0.0, float(self._txt_car.width), float(self._txt_car.height))
    car_dst = rl.Rectangle(draw_x, draw_y, icon_w, icon_h)
    rl.draw_texture_pro(self._txt_car, car_src, car_dst, rl.Vector2(0.0, 0.0), 0.0, rl.Color(255, 255, 255, 150))

  def _render(self, rect: rl.Rectangle) -> None:
    """
    渲染函式：
    依 probTime 對齊實際時間軸 t 所得的標記距離由遠到近（Painter's Algorithm）逐一繪製：
      - 長度 >= 2：直出原始 (x, y) 呼叫 _map_line_to_polygon + draw_polygon(Gradient) 繪製 lead.a 加減速變色軌跡帶
        （與 car.png 同步寬度縮放）+ 純白車體與信心度外擴輪廓光暈。
      - 長度 == 1：僅繪製純白車體與信心度外擴輪廓光暈。
    """
    # 如果清單為空，代表尚未收到任何 modelV2 資料，直接返回
    if not self.leads_list:
      return

    # 確保 model_renderer 的裁切框已初始化（防止首幀渲染順序早於 ModelRenderer 時裁切框為 0x0）
    if self.model_renderer._clip_region.width <= 0 or self.model_renderer._clip_region.height <= 0:
      self.model_renderer._clip_region = rl.Rectangle(
        rect.x - 500, rect.y - 500, rect.width + 1000, rect.height + 1000
      )

    # 取得路徑的高度偏移量 (Z 軸) 與相機橫向安裝偏移量，與 ModelRenderer 保持一致的投影基準
    offset_z = self.model_renderer._path_offset_z
    camera_offset = float(self.model_renderer._camera_offset)

    # 依 probTime 對齊實際時間軸 t 計算各目標標記位置，並由遠到近排序確保遮擋順序正確
    render_items = []
    for lead in self.leads_list:
      t_arr = np.asarray(lead.t, dtype=np.float32)
      x_arr = np.asarray(lead.x, dtype=np.float32)
      y_arr = np.asarray(lead.y, dtype=np.float32)
      a_arr = np.asarray(lead.a, dtype=np.float32)

      prob_t = float(lead.probTime)
      mark_x = float(np.interp(prob_t, t_arr, x_arr))
      mark_y = float(np.interp(prob_t, t_arr, y_arr))
      render_items.append((lead, x_arr, y_arr, a_arr, mark_x, mark_y))

    render_items.sort(key=lambda item: item[4], reverse=True)

    for lead, x_arr, y_arr, a_arr, mark_x, mark_y in render_items:
      # 計算信心度顏色 (紅 -> 黃 -> 綠)，套用於外擴輪廓光暈
      base_rgb = self._get_confidence_rgb(float(lead.prob))

      # 資料點數 >= 2 才繪製 3D 軌跡帶；單點資料則僅繪製車輛標記
      if len(x_arr) >= 2:
        self._draw_trajectory_ribbon(rect, x_arr, y_arr, a_arr, offset_z, camera_offset)

      # 在 probTime 對應時間軸位置繪製純白 car.png 與信心度外擴輪廓光暈
      self._draw_car_marker(mark_x, mark_y, base_rgb, offset_z, camera_offset)
