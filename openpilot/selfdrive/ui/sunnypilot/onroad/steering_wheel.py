import numpy as np
import raylib_nb as rl
from openpilot.system.ui.lib.application import gui_app, FontWeight, ASSETS_DIR
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.common.filter_simple import FirstOrderFilter

STATUSES = tuple(UIStatus)
DIMMED_ICON_ALPHA = 0.5
WHEEL_SIZE = 200
# 外輪廓擴展粗細
OUTLINE_THICKNESS = 6
WHEEL_WHITE = rl.Color(255, 255, 255, 255)
WHEEL_GREEN = rl.Color(0, 255, 64, 255)
WHEEL_ORANGE = rl.Color(255, 115, 0, 255)
WHEEL_RED = rl.Color(255, 0, 0, 255)


class SteeringWheelRenderer(Widget):
  def __init__(self):
    super().__init__()
    # 字體設定
    self.label_size = 26
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)

    # 載入方向盤基礎圖示與發光高光紋理
    self._txt_wheel: rl.Texture = gui_app.texture('../../sunnypilot/selfdrive/assets/offroad/icon_lateral.png', WHEEL_SIZE, WHEEL_SIZE)
    self._txt_wheel_highlight = self._glow_highlight_texture('../../sunnypilot/selfdrive/assets/offroad/icon_lateral.png', WHEEL_SIZE)
    self._txt_wheel_outline = self._outline_texture('../../sunnypilot/selfdrive/assets/offroad/icon_lateral.png', WHEEL_SIZE, OUTLINE_THICKNESS)

    # 計算每幀時間間隔（dt），用於一階低通濾波器時間常數初始化
    dt = 1 / gui_app.target_fps
    # 方向盤轉角啟用/熄火平滑濾波器，避免點火狀態切換時角度瞬間跳動
    self._wheel_angle_filter = FirstOrderFilter(0.0, 0.1, dt)
    self._wheel_override_filter = FirstOrderFilter(0.0, 0.1, dt)

    # 為每個 UIStatus 建立獨立的一階低通濾波器，用於平滑各狀態權重過渡（取代原有的 self._update()）
    # 預設在 DISENGAGED 狀態下起始權重為 1.0，其餘狀態為 0.0
    self._status_filters: dict[UIStatus, FirstOrderFilter] = {
      status: FirstOrderFilter(1.0 if status == UIStatus.DISENGAGED else 0.0, 0.1, dt)
      for status in STATUSES
    }

  def _update_state(self) -> None:
    # 依據目前 ui_state.status 更新所有狀態濾波器，使目標狀態權重平滑趨近 1.0、其餘趨近 0.0
    current_status = ui_state.status
    for status, status_filter in self._status_filters.items():
      status_filter.update(1.0 if status == current_status else 0.0)

    model = ui_state.sm['modelV2']
    if ui_state.sm.valid['modelV2']:
      steerOverrideProbs = model.meta.disengagePredictions.steerOverrideProbs
      steerOverrideProb = sum(steerOverrideProbs) / len(steerOverrideProbs)
      self._wheel_override_filter.update(steerOverrideProb)

  def _render(self, rect: rl.Rectangle) -> None:
    # 計算橫向/完整介入狀態的平滑總權重，用於控制發光高光層透明度
    engaged = self._weight(UIStatus.ENGAGED) + self._weight(UIStatus.LAT_ONLY)
    # 依據各狀態濾波器權重混合出基礎狀態顏色，不再額外往 WHEEL_ORANGE 插值（內部維持當前顏色）
    wheel_color = self._color({UIStatus.ENGAGED: WHEEL_GREEN, UIStatus.OVERRIDE: WHEEL_WHITE, UIStatus.DISENGAGED: WHEEL_WHITE})
    wheel_txt = self._txt_wheel

    # 將接管機率線性插值計算外輪廓顏色（由綠轉紅）
    override_t = self._wheel_override_filter.x
    outline_color = self._lerp_color(WHEEL_GREEN, WHEEL_RED, override_t)

    # pos
    pos_x = int(rect.x - 20 - wheel_txt.width / 2 + rect.width)
    pos_y = int(rect.y + 20 + wheel_txt.height / 2)
    # ease between the live angle and rest on ignition changes; carState keeps its last angle once stopped
    rotation = -ui_state.sm['carState'].steeringAngleDeg * self._wheel_angle_filter.update(ui_state.started and ui_state.received_since_started('carState'))

    # 改用統一的 _weight() 讀取 DISENGAGED 權重，移除原本不存在的 self._status.weight()
    alpha = 255 * (1 - (1 - DIMMED_ICON_ALPHA) * self._weight(UIStatus.DISENGAGED))

    # 先繪製外輪廓層（由綠轉紅），避免覆蓋方向盤本體的內部顏色
    rl.draw_texture_pro(self._txt_wheel_outline, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation,
                        rl.Color(outline_color.r, outline_color.g, outline_color.b, int(alpha)))

    # 繪製方向盤本體（內部維持當前狀態顏色）與發光高光層
    rl.draw_texture_pro(wheel_txt, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(wheel_color.r, wheel_color.g, wheel_color.b, int(alpha)))
    rl.draw_texture_pro(self._txt_wheel_highlight, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(255, 255, 255, int(alpha * engaged)))

  def _color(self, colors: dict[UIStatus, rl.Color]) -> rl.Color:
    # 補齊未顯式指定顏色的衍生狀態對應（LAT_ONLY 沿用 ENGAGED，LONG_ONLY 沿用 DISENGAGED）
    colors = {UIStatus.LAT_ONLY: colors[UIStatus.ENGAGED], UIStatus.LONG_ONLY: colors[UIStatus.DISENGAGED], **colors}
    # 改由 self._status_filters 取得各狀態目前的平滑權重進行 RGBA 加權混合
    weights = (self._status_filters[s].x for s in STATUSES)
    rgba = sum(w * np.array([c.r, c.g, c.b, c.a], dtype=float) for w, c in zip(weights, (colors[s] for s in STATUSES), strict=True))
    return rl.Color(*np.round(rgba).astype(int).tolist())

  @staticmethod
  def _lerp_color(a: rl.Color, b: rl.Color, t: float) -> rl.Color:
    # 在顏色 a 與顏色 b 之間依比例 t 進行線性插值
    return rl.Color(*(round(x + (y - x) * t) for x, y in zip((a.r, a.g, a.b, a.a), (b.r, b.g, b.b, b.a), strict=True)))

  def _weight(self, status: UIStatus) -> float:
    # 直接回傳指定狀態濾波器當前的平滑輸出值（取代原本的 self._update()[STATUSES.index(status)]）
    return float(self._status_filters[status].x)

  def _outline_texture(self, asset: str, size: int, thickness: int = 4) -> rl.Texture:
    # 載入原始圖示並擷取 Alpha 通道作為輪廓擴張基底
    image = gui_app._load_image_from_path(str(ASSETS_DIR / asset), size, size)
    w, h = image.width, image.height
    alpha = np.frombuffer(image.to_bytes(w * h * 4), dtype=np.uint8).reshape(h, w, 4)[..., 3] / 255.0
    rl.unload_image(image)

    # 使用純 NumPy 圓形核進行形態學膨脹（dilation），產生外擴後的圖示遮罩
    padded = np.pad(alpha, thickness, mode='constant', constant_values=0.0)
    dilated = np.zeros_like(alpha)
    for dy in range(-thickness, thickness + 1):
      for dx in range(-thickness, thickness + 1):
        if dx * dx + dy * dy <= thickness * thickness:
          # 取圓形半徑內所有偏移位置的最大值，形成平滑外擴邊界
          shifted = padded[thickness + dy:thickness + dy + h, thickness + dx:thickness + dx + w]
          np.maximum(dilated, shifted, out=dilated)

    # 扣除原始圖示內部 Alpha，僅保留外輪廓區域，避免半透明狀態下與內部顏色混色
    outline_alpha = np.clip(dilated - alpha, 0.0, 1.0)
    rgba = np.full((h, w, 4), 255, dtype=np.uint8)
    rgba[..., 3] = np.clip(outline_alpha * 255.0, 0, 255).astype(np.uint8)

    # 將純白外輪廓 RGBA 緩衝區上傳至 GPU 建立雙線性過濾紋理
    texture = rl.load_texture_from_image(rl.Image(None, w, h, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8))
    rl.update_texture(texture, np.ascontiguousarray(rgba))
    rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    texture.width, texture.height = size, size
    return texture

  def _glow_highlight_texture(self, asset: str, size: int, center: tuple[float, float] = (0.5, 0.5),
                             radius: tuple[float, float] = (0.5, 0.5)) -> rl.Texture:
    # 載入原始圖示並擷取 Alpha 通道作為發光遮罩基底
    image = gui_app._load_image_from_path(str(ASSETS_DIR / asset), size, size)
    w, h = image.width, image.height
    alpha = np.frombuffer(image.to_bytes(w * h * 4), dtype=np.uint8).reshape(h, w, 4)[..., 3] / 255.0
    rl.unload_image(image)

    # 計算中心向外的徑向衰減權重，產生白色柔和發光漸層
    yy, xx = np.mgrid[:h, :w]
    r = np.hypot(((xx + 0.5) / w - center[0]) / radius[0], ((yy + 0.5) / h - center[1]) / radius[1])
    rgba = np.full((h, w, 4), 255, dtype=np.uint8)
    rgba[..., 3] = np.clip(alpha * 128 * (1 - r), 0, 255)

    # 將 NumPy RGBA 緩衝區上傳至 GPU 建立雙線性過濾紋理
    texture = rl.load_texture_from_image(rl.Image(None, w, h, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8))
    rl.update_texture(texture, np.ascontiguousarray(rgba))
    rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    texture.width, texture.height = size, size
    return texture

  def __del__(self) -> None:
    # 釋放動態建立的發光高光與外輪廓 GPU 紋理，避免記憶體洩漏
    if getattr(self, '_txt_wheel_highlight', None) is not None:
      rl.unload_texture(self._txt_wheel_highlight)
    if getattr(self, '_txt_wheel_outline', None) is not None:
      rl.unload_texture(self._txt_wheel_outline)
