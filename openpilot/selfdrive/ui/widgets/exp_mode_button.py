"""
首頁的「E2E 模式 / 輕鬆模式」按鈕（tici / tizi 大 UI）。

沿用舊版 openpilot 的 ExperimentalModeButton（實驗模式移除前），改名為 E2E 模式，並改寫成 raylib_nb 版本：
  - 顯示目前模式（E2E 模式：橘紅漸層；輕鬆模式：青藍漸層）
  - 點擊開啟設定 →「切換」頁，在那裡切換模式（第一次開啟 E2E 模式需確認說明）
  - 參數沿用 ExperimentalMode（true = E2E 模式，false = 輕鬆模式）
"""
import raylib_nb as rl
from openpilot.common.params import Params
from openpilot.system.ui.lib.application import gui_app, FontWeight, FONT_SCALE, ASSETS_DIR
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget

PNG_MAGIC = b"\x89PNG"


def asset_ready(asset_path: str) -> bool:
  """圖示是否為真正的 PNG（不是缺檔或尚未下載的 git LFS 指標檔）。

  gui_app.texture() 遇到缺檔或 LFS 指標檔會載入 0×0 圖片，縮放時除以零而讓 UI 當掉；
  E2E 模式的圖示是從舊版還原的 LFS 檔，先檢查再載入，沒有圖示也能正常顯示文字。
  """
  try:
    with open(ASSETS_DIR.joinpath(asset_path), "rb") as f:
      return f.read(4) == PNG_MAGIC
  except OSError:
    return False


def safe_texture(asset_path: str, width: float, height: float):
  return gui_app.texture(asset_path, width, height) if asset_ready(asset_path) else None


class ExperimentalModeButton(Widget):
  def __init__(self):
    super().__init__()

    self.img_width = 80
    self.horizontal_padding = 25
    self.button_height = 125

    self.params = Params()
    self.experimental_mode = self.params.get_bool("ExperimentalMode")

    self.chill_pixmap = safe_texture("icons/couch.png", self.img_width, self.img_width)
    self.experimental_pixmap = safe_texture("icons/experimental_grey.png", self.img_width, self.img_width)

  def show_event(self):
    super().show_event()
    self.experimental_mode = self.params.get_bool("ExperimentalMode")

  def _update_state(self):
    # 車距鍵長按、onroad 按鈕、opview、sunnylink 都可能改模式：約每 0.5 秒重讀一次
    self._frame = getattr(self, "_frame", 0) + 1
    if self._frame % 30 == 0:
      self.experimental_mode = self.params.get_bool("ExperimentalMode")

  def _get_gradient_colors(self):
    alpha = 0xCC if self.is_pressed else 0xFF

    if self.experimental_mode:
      return rl.Color(255, 155, 63, alpha), rl.Color(219, 56, 34, alpha)
    else:
      return rl.Color(20, 255, 171, alpha), rl.Color(35, 149, 255, alpha)

  def _draw_gradient_background(self, rect):
    start_color, end_color = self._get_gradient_colors()
    rl.draw_rectangle_gradient_h(int(rect.x), int(rect.y), int(rect.width), int(rect.height), start_color, end_color)

  def _render(self, rect):
    rl.begin_scissor_mode(int(rect.x), int(rect.y), int(rect.width), int(rect.height))
    self._draw_gradient_background(rect)
    rl.draw_rectangle_rounded_lines_ex(self._rect, 0.19, 10, 5, rl.BLACK)
    rl.end_scissor_mode()

    # Draw vertical separator line
    line_x = rect.x + rect.width - self.img_width - (2 * self.horizontal_padding)
    separator_color = rl.Color(0, 0, 0, 77)  # 0x4d = 77
    rl.draw_line_ex(rl.Vector2(line_x, rect.y), rl.Vector2(line_x, rect.y + rect.height), 3, separator_color)

    # Draw text label (left aligned)
    text = tr("E2E MODE ON") if self.experimental_mode else tr("CHILL MODE ON")
    text_x = rect.x + self.horizontal_padding
    text_y = rect.y + rect.height / 2 - 45 * FONT_SCALE // 2  # Center vertically

    rl.draw_text_ex(gui_app.font(FontWeight.NORMAL), text, rl.Vector2(int(text_x), int(text_y)), 45, 0, rl.BLACK)

    # Draw icon (right aligned)
    current_icon = self.experimental_pixmap if self.experimental_mode else self.chill_pixmap
    if current_icon is None:
      return
    icon_x = rect.x + rect.width - self.horizontal_padding - self.img_width
    icon_y = rect.y + (rect.height - self.img_width) / 2
    icon_rect = rl.Rectangle(icon_x, icon_y, self.img_width, self.img_width)
    source_rect = rl.Rectangle(0, 0, current_icon.width, current_icon.height)
    rl.draw_texture_pro(current_icon, source_rect, icon_rect, rl.Vector2(0, 0), 0, rl.WHITE)
