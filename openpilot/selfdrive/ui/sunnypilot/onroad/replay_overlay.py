"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from __future__ import annotations

import time
from collections.abc import Callable

import raylib_nb as rl
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.ui.sunnypilot.replay.controller import ReplayStatus
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached

AUTO_HIDE_SEC = 8.0
TOP_BAR_HEIGHT = 128
BOTTOM_BAR_HEIGHT = 220
MARGIN = 30
BTN_H = 104
HIT_PAD = 18  # Extra invisible touch padding around buttons for easier finger taps
SEEK_HIT_PAD_Y = 44

# Flat translucent colors stay fast under software rendering on C3X/C4
BAR_BG = rl.Color(12, 12, 16, 205)
BTN_BG = rl.Color(48, 52, 62, 235)
BTN_ACCENT = rl.Color(26, 130, 82, 245)
BTN_DANGER = rl.Color(185, 45, 45, 245)
BADGE_BG = rl.Color(225, 135, 20, 245)
TRACK_BG = rl.Color(85, 90, 100, 230)
TRACK_FG = rl.Color(42, 195, 125, 255)
TEXT_DIM = rl.Color(200, 205, 215, 255)

STREAM_LABELS = {
  VisionStreamType.VISION_STREAM_NARROW_ROAD: "ROAD",
  VisionStreamType.VISION_STREAM_WIDE_ROAD: "WIDE",
  VisionStreamType.VISION_STREAM_CABIN: "CABIN",
}


def _fmt_time(sec: float) -> str:
  sec = max(0, int(sec))
  m, s = divmod(sec, 60)
  h, m = divmod(m, 60)
  if h > 0:
    return f"{h}:{m:02d}:{s:02d}"
  return f"{m:02d}:{s:02d}"


def _expand(rect: rl.Rectangle, pad_x: float, pad_y: float | None = None) -> rl.Rectangle:
  py = pad_x if pad_y is None else pad_y
  return rl.Rectangle(rect.x - pad_x, rect.y - py, rect.width + pad_x * 2, rect.height + py * 2)


class ReplayOverlay:
  """Lightweight, native-event touch overlay for controlling an active tools/replay session."""

  def __init__(self):
    self._visible = True
    self._last_interaction = time.monotonic()
    self._dragging_seek = False
    self._seek_preview_ratio = 0.0
    self._press_woke_overlay = False

    # Hit rectangles updated on every draw
    self._top_bar = rl.Rectangle(0, 0, 0, 0)
    self._bottom_bar = rl.Rectangle(0, 0, 0, 0)
    self._btn_exit = rl.Rectangle(0, 0, 0, 0)
    self._btn_back10 = rl.Rectangle(0, 0, 0, 0)
    self._btn_play = rl.Rectangle(0, 0, 0, 0)
    self._btn_fwd10 = rl.Rectangle(0, 0, 0, 0)
    self._btn_speed = rl.Rectangle(0, 0, 0, 0)
    self._btn_cam = rl.Rectangle(0, 0, 0, 0)
    self._seek_track = rl.Rectangle(0, 0, 0, 0)

    self._on_exit: Callable[[], None] | None = None
    self._on_toggle_pause: Callable[[], None] | None = None
    self._on_seek: Callable[[float], None] | None = None
    self._on_seek_rel: Callable[[float], None] | None = None
    self._on_cycle_speed: Callable[[], None] | None = None
    self._on_cycle_camera: Callable[[], None] | None = None

  def set_callbacks(
    self,
    on_exit: Callable[[], None],
    on_toggle_pause: Callable[[], None],
    on_seek: Callable[[float], None],
    on_seek_rel: Callable[[float], None],
    on_cycle_speed: Callable[[], None],
    on_cycle_camera: Callable[[], None],
  ) -> None:
    self._on_exit = on_exit
    self._on_toggle_pause = on_toggle_pause
    self._on_seek = on_seek
    self._on_seek_rel = on_seek_rel
    self._on_cycle_speed = on_cycle_speed
    self._on_cycle_camera = on_cycle_camera

  def show(self) -> None:
    self._visible = True
    self._last_interaction = time.monotonic()

  def handle_press(self, mouse_pos: MousePos, status: ReplayStatus) -> None:
    """Called from Widget._handle_mouse_press (never misses quick taps between frames)."""
    pt = rl.Vector2(mouse_pos.x, mouse_pos.y)
    self._press_woke_overlay = False

    if not self._visible:
      self.show()
      self._press_woke_overlay = True
      return

    self._last_interaction = time.monotonic()

    # Start seek bar drag if touching anywhere near the track
    seek_hit = _expand(self._seek_track, 12, SEEK_HIT_PAD_Y)
    if rl.check_collision_point_rec(pt, seek_hit) and status.duration_sec > 0:
      self._dragging_seek = True
      self._seek_preview_ratio = self._ratio_from_x(mouse_pos.x)

  def handle_release(self, mouse_pos: MousePos, status: ReplayStatus) -> None:
    """Called from Widget._handle_mouse_release (reliable even under 10-20 FPS rendering)."""
    if self._press_woke_overlay:
      self._press_woke_overlay = False
      return

    pt = rl.Vector2(mouse_pos.x, mouse_pos.y)
    self._last_interaction = time.monotonic()

    if self._dragging_seek:
      self._dragging_seek = False
      self._seek_preview_ratio = self._ratio_from_x(mouse_pos.x)
      if self._on_seek and status.duration_sec > 0:
        target = status.min_sec + self._seek_preview_ratio * status.duration_sec
        self._on_seek(target)
      return

    if not self._visible:
      self.show()
      return

    # Generous expanded hit-boxes so buttons are easy to tap on moving/offroad touchscreens
    if rl.check_collision_point_rec(pt, _expand(self._btn_exit, HIT_PAD)):
      if self._on_exit:
        self._on_exit()
      return
    if rl.check_collision_point_rec(pt, _expand(self._btn_back10, HIT_PAD)):
      if self._on_seek_rel:
        self._on_seek_rel(-10.0)
      return
    if rl.check_collision_point_rec(pt, _expand(self._btn_play, HIT_PAD)):
      if self._on_toggle_pause:
        self._on_toggle_pause()
      return
    if rl.check_collision_point_rec(pt, _expand(self._btn_fwd10, HIT_PAD)):
      if self._on_seek_rel:
        self._on_seek_rel(10.0)
      return
    if rl.check_collision_point_rec(pt, _expand(self._btn_speed, HIT_PAD)):
      if self._on_cycle_speed:
        self._on_cycle_speed()
      return
    if rl.check_collision_point_rec(pt, _expand(self._btn_cam, HIT_PAD)):
      if self._on_cycle_camera:
        self._on_cycle_camera()
      return

    # Also handle single tap on seek bar if press didn't arm drag
    seek_hit = _expand(self._seek_track, 12, SEEK_HIT_PAD_Y)
    if rl.check_collision_point_rec(pt, seek_hit) and status.duration_sec > 0:
      ratio = self._ratio_from_x(mouse_pos.x)
      if self._on_seek:
        self._on_seek(status.min_sec + ratio * status.duration_sec)
      return

    # Tapping outside control bars hides the overlay
    in_top = rl.check_collision_point_rec(pt, self._top_bar)
    in_bottom = rl.check_collision_point_rec(pt, self._bottom_bar)
    if not in_top and not in_bottom:
      self._visible = False

  def update(self, status: ReplayStatus) -> None:
    """Update continuous seek drag preview and auto-hide timer."""
    if self._dragging_seek:
      self._last_interaction = time.monotonic()
      self._seek_preview_ratio = self._ratio_from_x(rl.get_mouse_position().x)

    if self._visible and not status.paused and not self._dragging_seek and not status.error:
      if (time.monotonic() - self._last_interaction) > AUTO_HIDE_SEC:
        self._visible = False

  def render(self, rect: rl.Rectangle, status: ReplayStatus, current_stream: VisionStreamType, can_switch_cam: bool) -> None:
    font_bold = gui_app.font(FontWeight.BOLD)
    font_med = gui_app.font(FontWeight.MEDIUM)

    # Always show a compact REPLAY badge even when controls auto-hide
    if not self._visible and not status.error:
      badge_rect = rl.Rectangle(rect.x + 28, rect.y + 24, 150, 48)
      rl.draw_rectangle_rec(badge_rect, BADGE_BG)
      self._draw_centered_text(font_bold, "REPLAY", badge_rect, 28, rl.BLACK)
      return

    # Top bar
    self._top_bar = rl.Rectangle(rect.x, rect.y, rect.width, TOP_BAR_HEIGHT)
    rl.draw_rectangle_rec(self._top_bar, BAR_BG)

    badge_rect = rl.Rectangle(rect.x + MARGIN, rect.y + 34, 160, 60)
    rl.draw_rectangle_rec(badge_rect, BADGE_BG)
    self._draw_centered_text(font_bold, "REPLAY", badge_rect, 30, rl.BLACK)

    title = status.route or tr("Loading...")
    rl.draw_text_ex(
      font_med,
      title,
      rl.Vector2(badge_rect.x + badge_rect.width + 24, rect.y + 42),
      36 * FONT_SCALE,
      0,
      rl.WHITE,
    )

    exit_w = 210
    self._btn_exit = rl.Rectangle(rect.x + rect.width - MARGIN - exit_w, rect.y + 18, exit_w, 92)
    rl.draw_rectangle_rec(self._btn_exit, BTN_DANGER)
    self._draw_centered_text(font_bold, tr("Exit"), self._btn_exit, 36, rl.WHITE)

    # Optional center error / connecting banner
    if status.error:
      err_rect = rl.Rectangle(rect.x + 80, rect.y + rect.height / 2 - 70, rect.width - 160, 140)
      rl.draw_rectangle_rec(err_rect, BAR_BG)
      self._draw_centered_text(font_med, status.error[:80], err_rect, 32, rl.Color(255, 110, 110, 255))
    elif status.running and not status.connected:
      wait_rect = rl.Rectangle(rect.x + rect.width / 2 - 220, rect.y + rect.height / 2 - 48, 440, 96)
      rl.draw_rectangle_rec(wait_rect, BAR_BG)
      self._draw_centered_text(font_med, tr("Loading route..."), wait_rect, 36, rl.WHITE)

    # Bottom control bar
    self._bottom_bar = rl.Rectangle(rect.x, rect.y + rect.height - BOTTOM_BAR_HEIGHT, rect.width, BOTTOM_BAR_HEIGHT)
    rl.draw_rectangle_rec(self._bottom_bar, BAR_BG)

    # Seek bar row
    time_w = 136
    track_h = 18
    track_y = self._bottom_bar.y + 40
    track_x = rect.x + MARGIN + time_w
    track_w = max(120.0, rect.width - MARGIN * 2 - time_w * 2)
    self._seek_track = rl.Rectangle(track_x, track_y, track_w, track_h)

    cur_sec = status.min_sec + self._seek_preview_ratio * status.duration_sec if self._dragging_seek else status.current_sec
    rl.draw_text_ex(font_med, _fmt_time(cur_sec), rl.Vector2(rect.x + MARGIN, track_y - 12), 34 * FONT_SCALE, 0, rl.WHITE)
    rl.draw_text_ex(font_med, _fmt_time(status.max_sec), rl.Vector2(track_x + track_w + 18, track_y - 12), 34 * FONT_SCALE, 0, TEXT_DIM)

    rl.draw_rectangle_rec(self._seek_track, TRACK_BG)
    ratio = self._seek_preview_ratio if self._dragging_seek else status.progress
    fill_w = max(0.0, self._seek_track.width * ratio)
    if fill_w > 1.0:
      rl.draw_rectangle_rec(rl.Rectangle(self._seek_track.x, self._seek_track.y, fill_w, track_h), TRACK_FG)
    # Draw larger thumb indicator on seek bar for clear touch feedback
    thumb_x = self._seek_track.x + fill_w
    rl.draw_rectangle(int(thumb_x - 10), int(track_y - 14), 20, track_h + 28, rl.WHITE)

    # Control buttons row
    btn_y = self._bottom_bar.y + 92
    gap = 24
    x = rect.x + MARGIN

    self._btn_back10 = rl.Rectangle(x, btn_y, 160, BTN_H)
    rl.draw_rectangle_rec(self._btn_back10, BTN_BG)
    self._draw_centered_text(font_bold, "-10s", self._btn_back10, 34, rl.WHITE)
    x += 160 + gap

    self._btn_play = rl.Rectangle(x, btn_y, 220, BTN_H)
    rl.draw_rectangle_rec(self._btn_play, BTN_ACCENT)
    play_label = tr("Play") if status.paused else tr("Pause")
    self._draw_centered_text(font_bold, play_label, self._btn_play, 36, rl.WHITE)
    x += 220 + gap

    self._btn_fwd10 = rl.Rectangle(x, btn_y, 160, BTN_H)
    rl.draw_rectangle_rec(self._btn_fwd10, BTN_BG)
    self._draw_centered_text(font_bold, "+10s", self._btn_fwd10, 34, rl.WHITE)

    # Right-aligned speed & camera buttons
    cam_w = 190
    speed_w = 156
    self._btn_cam = rl.Rectangle(rect.x + rect.width - MARGIN - cam_w, btn_y, cam_w, BTN_H)
    cam_color = BTN_BG if can_switch_cam else rl.Color(35, 35, 40, 180)
    rl.draw_rectangle_rec(self._btn_cam, cam_color)
    cam_label = STREAM_LABELS.get(current_stream, "ROAD")
    self._draw_centered_text(font_bold, cam_label, self._btn_cam, 34, rl.WHITE if can_switch_cam else TEXT_DIM)

    self._btn_speed = rl.Rectangle(self._btn_cam.x - gap - speed_w, btn_y, speed_w, BTN_H)
    rl.draw_rectangle_rec(self._btn_speed, BTN_BG)
    self._draw_centered_text(font_bold, f"{status.speed:.1f}x", self._btn_speed, 34, rl.WHITE)

  def _ratio_from_x(self, x: float) -> float:
    if self._seek_track.width <= 0:
      return 0.0
    return max(0.0, min(1.0, (x - self._seek_track.x) / self._seek_track.width))

  @staticmethod
  def _draw_centered_text(font: rl.Font, text: str, rect: rl.Rectangle, base_size: int, color: rl.Color) -> None:
    size = base_size * FONT_SCALE
    measured = measure_text_cached(font, text, base_size)
    tx = rect.x + (rect.width - measured.x) / 2
    ty = rect.y + (rect.height - measured.y) / 2
    rl.draw_text_ex(font, text, rl.Vector2(tx, ty), size, 0, color)
