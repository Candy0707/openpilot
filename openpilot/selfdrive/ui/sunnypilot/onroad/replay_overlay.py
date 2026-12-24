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
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached

AUTO_HIDE_SEC = 4.5
TOP_BAR_HEIGHT = 110
BOTTOM_BAR_HEIGHT = 185
MARGIN = 30
BTN_H = 84

# Simple flat translucent colors to stay fast under software rendering on C3X/C4
BAR_BG = rl.Color(12, 12, 16, 205)
BTN_BG = rl.Color(48, 52, 62, 230)
BTN_ACCENT = rl.Color(26, 130, 82, 240)
BTN_DANGER = rl.Color(185, 45, 45, 240)
BADGE_BG = rl.Color(225, 135, 20, 240)
TRACK_BG = rl.Color(85, 90, 100, 220)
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


class ReplayOverlay:
  """Lightweight touch overlay for controlling an active tools/replay session."""

  def __init__(self):
    self._visible = True
    self._last_interaction = time.monotonic()
    self._dragging_seek = False
    self._seek_preview_ratio = 0.0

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

  def handle_input(self, status: ReplayStatus) -> None:
    """Process mouse/touch events for overlay toggle, buttons, and seek bar."""
    mouse = rl.get_mouse_position()
    pressed = rl.is_mouse_button_pressed(rl.MouseButton.MOUSE_BUTTON_LEFT)
    down = rl.is_mouse_button_down(rl.MouseButton.MOUSE_BUTTON_LEFT)
    released = rl.is_mouse_button_released(rl.MouseButton.MOUSE_BUTTON_LEFT)

    if pressed:
      if not self._visible:
        self.show()
        return

      self._last_interaction = time.monotonic()

      # Check seek bar drag start (with generous vertical touch padding)
      seek_hit = rl.Rectangle(
        self._seek_track.x,
        self._seek_track.y - 26,
        self._seek_track.width,
        self._seek_track.height + 52,
      )
      if rl.check_collision_point_rec(mouse, seek_hit) and status.duration_sec > 0:
        self._dragging_seek = True
        self._seek_preview_ratio = self._ratio_from_x(mouse.x)
        return

      if rl.check_collision_point_rec(mouse, self._btn_exit):
        if self._on_exit:
          self._on_exit()
        return
      if rl.check_collision_point_rec(mouse, self._btn_back10):
        if self._on_seek_rel:
          self._on_seek_rel(-10.0)
        return
      if rl.check_collision_point_rec(mouse, self._btn_play):
        if self._on_toggle_pause:
          self._on_toggle_pause()
        return
      if rl.check_collision_point_rec(mouse, self._btn_fwd10):
        if self._on_seek_rel:
          self._on_seek_rel(10.0)
        return
      if rl.check_collision_point_rec(mouse, self._btn_speed):
        if self._on_cycle_speed:
          self._on_cycle_speed()
        return
      if rl.check_collision_point_rec(mouse, self._btn_cam):
        if self._on_cycle_camera:
          self._on_cycle_camera()
        return

      # Tapping outside control bars hides the overlay immediately
      in_top = rl.check_collision_point_rec(mouse, self._top_bar)
      in_bottom = rl.check_collision_point_rec(mouse, self._bottom_bar)
      if not in_top and not in_bottom:
        self._visible = False
        return

    if self._dragging_seek:
      self._last_interaction = time.monotonic()
      if down:
        self._seek_preview_ratio = self._ratio_from_x(mouse.x)
      if released:
        self._dragging_seek = False
        if self._on_seek and status.duration_sec > 0:
          target = status.min_sec + self._seek_preview_ratio * status.duration_sec
          self._on_seek(target)

    # Auto-hide when actively playing and untouched
    if self._visible and not status.paused and not self._dragging_seek and not status.error:
      if (time.monotonic() - self._last_interaction) > AUTO_HIDE_SEC:
        self._visible = False

  def render(self, rect: rl.Rectangle, status: ReplayStatus, current_stream: VisionStreamType, can_switch_cam: bool) -> None:
    font_bold = gui_app.font(FontWeight.BOLD)
    font_med = gui_app.font(FontWeight.MEDIUM)

    # Always show a compact REPLAY badge even when controls auto-hide
    if not self._visible and not status.error:
      badge_rect = rl.Rectangle(rect.x + 28, rect.y + 24, 150, 48)
      rl.draw_rectangle_rounded(badge_rect, 0.35, 8, BADGE_BG)
      self._draw_centered_text(font_bold, "REPLAY", badge_rect, 28, rl.BLACK)
      return

    # Top bar
    self._top_bar = rl.Rectangle(rect.x, rect.y, rect.width, TOP_BAR_HEIGHT)
    rl.draw_rectangle_rec(self._top_bar, BAR_BG)

    badge_rect = rl.Rectangle(rect.x + MARGIN, rect.y + 28, 160, 54)
    rl.draw_rectangle_rounded(badge_rect, 0.3, 8, BADGE_BG)
    self._draw_centered_text(font_bold, "REPLAY", badge_rect, 30, rl.BLACK)

    title = status.route or tr("Loading...")
    rl.draw_text_ex(
      font_med,
      title,
      rl.Vector2(badge_rect.x + badge_rect.width + 24, rect.y + 34),
      36 * FONT_SCALE,
      0,
      rl.WHITE,
    )

    exit_w = 180
    self._btn_exit = rl.Rectangle(rect.x + rect.width - MARGIN - exit_w, rect.y + 18, exit_w, 74)
    rl.draw_rectangle_rounded(self._btn_exit, 0.25, 8, BTN_DANGER)
    self._draw_centered_text(font_bold, tr("Exit"), self._btn_exit, 34, rl.WHITE)

    # Optional center error / connecting banner
    if status.error:
      err_rect = rl.Rectangle(rect.x + 80, rect.y + rect.height / 2 - 70, rect.width - 160, 140)
      rl.draw_rectangle_rounded(err_rect, 0.15, 8, BAR_BG)
      self._draw_centered_text(font_med, status.error[:80], err_rect, 32, rl.Color(255, 110, 110, 255))
    elif status.running and not status.connected:
      wait_rect = rl.Rectangle(rect.x + rect.width / 2 - 220, rect.y + rect.height / 2 - 48, 440, 96)
      rl.draw_rectangle_rounded(wait_rect, 0.2, 8, BAR_BG)
      self._draw_centered_text(font_med, tr("Loading route..."), wait_rect, 36, rl.WHITE)

    # Bottom control bar
    self._bottom_bar = rl.Rectangle(rect.x, rect.y + rect.height - BOTTOM_BAR_HEIGHT, rect.width, BOTTOM_BAR_HEIGHT)
    rl.draw_rectangle_rec(self._bottom_bar, BAR_BG)

    # Seek bar row
    time_w = 130
    cur_text = _fmt_time(
      status.min_sec + self._seek_preview_ratio * status.duration_sec - status.min_sec
      if self._dragging_seek
      else max(0.0, status.current_sec - status.min_sec)
    )
    dur_text = _fmt_time(status.duration_sec)
    track_y = self._bottom_bar.y + 34
    track_h = 16
    self._seek_track = rl.Rectangle(
      rect.x + MARGIN + time_w,
      track_y,
      rect.width - (MARGIN + time_w) * 2,
      track_h,
    )

    rl.draw_text_ex(font_med, cur_text, rl.Vector2(rect.x + MARGIN, track_y - 12), 34 * FONT_SCALE, 0, TEXT_DIM)
    rl.draw_text_ex(
      font_med,
      dur_text,
      rl.Vector2(self._seek_track.x + self._seek_track.width + 20, track_y - 12),
      34 * FONT_SCALE,
      0,
      TEXT_DIM,
    )

    rl.draw_rectangle_rounded(self._seek_track, 0.5, 6, TRACK_BG)
    ratio = self._seek_preview_ratio if self._dragging_seek else status.progress
    fill_w = max(0.0, self._seek_track.width * ratio)
    if fill_w > 1.0:
      rl.draw_rectangle_rounded(
        rl.Rectangle(self._seek_track.x, self._seek_track.y, fill_w, track_h),
        0.5,
        6,
        TRACK_FG,
      )
    knob_x = int(self._seek_track.x + fill_w)
    knob_y = int(self._seek_track.y + track_h / 2)
    rl.draw_circle(knob_x, knob_y, 20 if self._dragging_seek else 16, rl.WHITE)

    # Control buttons row
    btn_y = self._bottom_bar.y + 78
    gap = 20
    x = rect.x + MARGIN

    self._btn_back10 = rl.Rectangle(x, btn_y, 130, BTN_H)
    rl.draw_rectangle_rounded(self._btn_back10, 0.25, 8, BTN_BG)
    self._draw_centered_text(font_bold, "-10s", self._btn_back10, 32, rl.WHITE)
    x += 130 + gap

    self._btn_play = rl.Rectangle(x, btn_y, 190, BTN_H)
    rl.draw_rectangle_rounded(self._btn_play, 0.25, 8, BTN_ACCENT)
    play_label = tr("Play") if status.paused else tr("Pause")
    self._draw_centered_text(font_bold, play_label, self._btn_play, 34, rl.WHITE)
    x += 190 + gap

    self._btn_fwd10 = rl.Rectangle(x, btn_y, 130, BTN_H)
    rl.draw_rectangle_rounded(self._btn_fwd10, 0.25, 8, BTN_BG)
    self._draw_centered_text(font_bold, "+10s", self._btn_fwd10, 32, rl.WHITE)

    # Right-aligned speed & camera buttons
    cam_w = 180
    speed_w = 140
    self._btn_cam = rl.Rectangle(rect.x + rect.width - MARGIN - cam_w, btn_y, cam_w, BTN_H)
    cam_color = BTN_BG if can_switch_cam else rl.Color(35, 35, 40, 180)
    rl.draw_rectangle_rounded(self._btn_cam, 0.25, 8, cam_color)
    cam_label = STREAM_LABELS.get(current_stream, "ROAD")
    self._draw_centered_text(font_bold, cam_label, self._btn_cam, 32, rl.WHITE if can_switch_cam else TEXT_DIM)

    self._btn_speed = rl.Rectangle(self._btn_cam.x - gap - speed_w, btn_y, speed_w, BTN_H)
    rl.draw_rectangle_rounded(self._btn_speed, 0.25, 8, BTN_BG)
    self._draw_centered_text(font_bold, f"{status.speed:.1f}x", self._btn_speed, 32, rl.WHITE)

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
