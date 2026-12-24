"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from __future__ import annotations

import datetime
import math
from collections.abc import Callable

import raylib_nb as rl
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.sunnypilot.replay.controller import (
  DEMO_ROUTE,
  ReplayOptions,
  ReplayRouteInfo,
  scan_local_routes,
)
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

CARD_BG = rl.Color(28, 30, 36, 255)
CARD_BG_PRESSED = rl.Color(52, 58, 72, 255)
CARD_BORDER = rl.Color(48, 52, 62, 255)
TOGGLE_ON = rl.Color(26, 130, 82, 255)
TOGGLE_OFF = rl.Color(55, 58, 68, 255)
ACCENT_BLUE = rl.Color(42, 98, 210, 255)
TEXT_MUTED = rl.Color(165, 170, 180, 255)

CARD_HEIGHT = 128
CARD_SPACING = 14
TAP_MAX_MOVE_PX = 36.0
SCROLL_FRICTION = 0.88


class _DisplayItem:
  """Pre-formatted strings cached once on refresh to keep software rendering fast."""
  __slots__ = ("route", "title", "subtitle")

  def __init__(self, route: ReplayRouteInfo):
    self.route = route
    if route.is_demo:
      self.title = tr("Demo Route") + f" ({DEMO_ROUTE.split('/')[1]})"
      self.subtitle = tr("Stream comma demo route (requires Wi-Fi)")
    else:
      self.title = route.route_name
      dt_str = datetime.datetime.fromtimestamp(route.latest_mtime).strftime("%Y-%m-%d %H:%M") if route.latest_mtime else ""
      mins = max(1, route.duration_approx_sec // 60)
      self.subtitle = f"{dt_str}  •  {route.segment_count} seg (~{mins}m)  •  {route.camera_badges}"


class ReplayListLayout(Widget):
  """Settings panel listing local routes under /data/media/0/realdata for on-device replay.

  Optimized for software rendering on C3X / C4:
  - Uses fast flat draw_rectangle_rec instead of many rounded rectangles per frame
  - Pre-formats route labels once in refresh_routes()
  - Includes smooth inertial drag scrolling and responsive tap detection
  """

  def __init__(self):
    super().__init__()
    self._options = ReplayOptions()
    self._on_start_replay: Callable[[ReplayRouteInfo, ReplayOptions], None] | None = None
    self._routes: list[ReplayRouteInfo] = []
    self._items: list[_DisplayItem] = []

    # Touch / inertial scroll state
    self._press_pos: rl.Vector2 | None = None
    self._last_drag_y: float = 0.0
    self._dragging_list: bool = False
    self._drag_moved: bool = False
    self._scroll_y: float = 0.0
    self._scroll_vel: float = 0.0
    self._max_scroll_y: float = 0.0
    self._status_msg: str = ""

    # Button hit rectangles
    self._btn_refresh = rl.Rectangle(0, 0, 0, 0)
    self._btn_wide = rl.Rectangle(0, 0, 0, 0)
    self._btn_cabin = rl.Rectangle(0, 0, 0, 0)
    self._btn_qcam = rl.Rectangle(0, 0, 0, 0)
    self._btn_sw = rl.Rectangle(0, 0, 0, 0)
    self._list_rect = rl.Rectangle(0, 0, 0, 0)

  def set_start_callback(self, callback: Callable[[ReplayRouteInfo, ReplayOptions], None]) -> None:
    self._on_start_replay = callback

  def show_event(self) -> None:
    super().show_event()
    self._press_pos = None
    self._dragging_list = False
    self._drag_moved = False
    self._scroll_vel = 0.0
    self._status_msg = ""
    self.refresh_routes()

  def refresh_routes(self) -> None:
    self._routes = scan_local_routes()
    demo = ReplayRouteInfo(
      route_name=DEMO_ROUTE,
      data_dir="",
      has_rlog=True,
      has_fcam=True,
      has_ecam=True,
      has_dcam=True,
      has_qcam=True,
      is_demo=True,
    )
    self._items = [_DisplayItem(r) for r in self._routes] + [_DisplayItem(demo)]
    self._scroll_y = 0.0
    self._scroll_vel = 0.0

  def _start_route(self, route: ReplayRouteInfo) -> None:
    if not self._on_start_replay:
      self._status_msg = "ERROR: callback missing"
      cloudlog.warning("ReplayListLayout: start callback is not set")
      return
    opts = ReplayOptions(
      load_wide_road=self._options.load_wide_road,
      load_cabin=self._options.load_cabin,
      use_qcam=self._options.use_qcam,
      no_hw_decoder=self._options.no_hw_decoder,
      loop=self._options.loop,
      cache_segments=self._options.cache_segments,
    )
    self._status_msg = f"Starting: {route.route_name}"
    cloudlog.info(f"ReplayListLayout: selected route {route.route_name}")
    self._on_start_replay(route, opts)

  def _handle_tap(self, pt: rl.Vector2) -> None:
    if rl.check_collision_point_rec(pt, self._btn_refresh):
      self.refresh_routes()
      self._status_msg = f"Refreshed ({len(self._routes)})"
      return
    if rl.check_collision_point_rec(pt, self._btn_wide):
      self._options.load_wide_road = not self._options.load_wide_road
      return
    if rl.check_collision_point_rec(pt, self._btn_cabin):
      self._options.load_cabin = not self._options.load_cabin
      return
    if rl.check_collision_point_rec(pt, self._btn_qcam):
      self._options.use_qcam = not self._options.use_qcam
      return
    if rl.check_collision_point_rec(pt, self._btn_sw):
      self._options.no_hw_decoder = not self._options.no_hw_decoder
      return

    if rl.check_collision_point_rec(pt, self._list_rect):
      # O(1) index calculation from scroll offset instead of scanning all rects
      step = CARD_HEIGHT + CARD_SPACING
      local_y = (pt.y - self._list_rect.y) + self._scroll_y
      idx = int(local_y // step)
      offset_in_card = local_y - idx * step
      if 0 <= idx < len(self._items) and offset_in_card <= CARD_HEIGHT:
        self._start_route(self._items[idx].route)

  def _poll_touch(self) -> None:
    mouse = rl.get_mouse_position()

    if rl.is_mouse_button_pressed(rl.MouseButton.MOUSE_BUTTON_LEFT):
      self._press_pos = mouse
      self._last_drag_y = mouse.y
      self._scroll_vel = 0.0
      self._drag_moved = False
      self._dragging_list = rl.check_collision_point_rec(mouse, self._list_rect)

    if self._dragging_list and rl.is_mouse_button_down(rl.MouseButton.MOUSE_BUTTON_LEFT):
      dy = mouse.y - self._last_drag_y
      self._last_drag_y = mouse.y
      if self._press_pos is not None and math.hypot(mouse.x - self._press_pos.x, mouse.y - self._press_pos.y) > TAP_MAX_MOVE_PX:
        self._drag_moved = True
      if dy != 0.0:
        self._scroll_y = max(0.0, min(self._max_scroll_y, self._scroll_y - dy))
        self._scroll_vel = -dy
    elif not self._dragging_list and abs(self._scroll_vel) > 0.5:
      self._scroll_y += self._scroll_vel
      self._scroll_vel *= SCROLL_FRICTION
      if self._scroll_y < 0.0:
        self._scroll_y = 0.0
        self._scroll_vel = 0.0
      elif self._scroll_y > self._max_scroll_y:
        self._scroll_y = self._max_scroll_y
        self._scroll_vel = 0.0

    # Also support mouse wheel on desktop / testing
    wheel = rl.get_mouse_wheel_move()
    if wheel != 0.0 and rl.check_collision_point_rec(mouse, self._list_rect):
      self._scroll_y = max(0.0, min(self._max_scroll_y, self._scroll_y - wheel * 80.0))

    if rl.is_mouse_button_released(rl.MouseButton.MOUSE_BUTTON_LEFT):
      press = self._press_pos
      moved = self._drag_moved
      self._press_pos = None
      self._dragging_list = False
      self._drag_moved = False
      if press is not None and not moved:
        self._handle_tap(mouse)

  def _render(self, rect: rl.Rectangle) -> None:
    font_bold = gui_app.font(FontWeight.BOLD)
    font_norm = gui_app.font(FontWeight.NORMAL)

    # Header row
    title = tr("Local Routes") + f" ({len(self._routes)})"
    rl.draw_text_ex(font_bold, title, rl.Vector2(rect.x, rect.y + 12), 46 * FONT_SCALE, 0, rl.WHITE)

    if self._status_msg:
      rl.draw_text_ex(
        font_norm,
        self._status_msg,
        rl.Vector2(rect.x + 420, rect.y + 22),
        26 * FONT_SCALE,
        0,
        rl.Color(255, 200, 90, 255),
      )

    ref_w = 170
    self._btn_refresh = rl.Rectangle(rect.x + rect.width - ref_w, rect.y, ref_w, 68)
    rl.draw_rectangle_rec(self._btn_refresh, ACCENT_BLUE)
    self._draw_btn_text(font_bold, tr("Refresh"), self._btn_refresh, 30)

    # Toggle pills row
    pill_y = rect.y + 84
    pill_h = 62
    gap = 16
    px = rect.x

    pills = (
      ("wide", "Wide", self._options.load_wide_road, 145),
      ("cabin", "Cabin", self._options.load_cabin, 150),
      ("qcam", "QCam", self._options.use_qcam, 150),
      ("sw", "SW Decode", self._options.no_hw_decoder, 210),
    )
    for key, label, enabled, w in pills:
      r = rl.Rectangle(px, pill_y, w, pill_h)
      rl.draw_rectangle_rec(r, TOGGLE_ON if enabled else TOGGLE_OFF)
      self._draw_btn_text(font_norm, label, r, 28)
      if key == "wide":
        self._btn_wide = r
      elif key == "cabin":
        self._btn_cabin = r
      elif key == "qcam":
        self._btn_qcam = r
      elif key == "sw":
        self._btn_sw = r
      px += w + gap

    # Update list bounds and process input before drawing so scroll feels immediate
    list_y = pill_y + pill_h + 24
    list_h = max(100.0, rect.height - (list_y - rect.y))
    self._list_rect = rl.Rectangle(rect.x, list_y, rect.width, list_h)

    step = CARD_HEIGHT + CARD_SPACING
    total_h = len(self._items) * step
    self._max_scroll_y = max(0.0, total_h - list_h)
    self._poll_touch()

    # Draw only the visible slice of cards inside scissor rect
    mouse = rl.get_mouse_position()
    is_down = rl.is_mouse_button_down(rl.MouseButton.MOUSE_BUTTON_LEFT)
    play_lbl = tr("Play")

    first_idx = max(0, int(self._scroll_y // step))
    last_idx = min(len(self._items), int((self._scroll_y + list_h) // step) + 2)

    rl.begin_scissor_mode(int(self._list_rect.x), int(self._list_rect.y), int(self._list_rect.width), int(self._list_rect.height))
    for i in range(first_idx, last_idx):
      item = self._items[i]
      y = self._list_rect.y + i * step - self._scroll_y
      card_rect = rl.Rectangle(self._list_rect.x, y, self._list_rect.width, CARD_HEIGHT)

      pressed = is_down and not self._drag_moved and rl.check_collision_point_rec(mouse, card_rect) and rl.check_collision_point_rec(mouse, self._list_rect)
      rl.draw_rectangle_rec(card_rect, CARD_BG_PRESSED if pressed else CARD_BG)
      rl.draw_rectangle_lines_ex(card_rect, 2, CARD_BORDER)

      rl.draw_text_ex(font_bold, item.title, rl.Vector2(card_rect.x + 28, card_rect.y + 20), 38 * FONT_SCALE, 0, rl.WHITE)
      rl.draw_text_ex(font_norm, item.subtitle, rl.Vector2(card_rect.x + 28, card_rect.y + 74), 28 * FONT_SCALE, 0, TEXT_MUTED)

      play_rect = rl.Rectangle(card_rect.x + card_rect.width - 166, card_rect.y + 26, 140, 76)
      rl.draw_rectangle_rec(play_rect, TOGGLE_ON)
      self._draw_btn_text(font_bold, play_lbl, play_rect, 32)
    rl.end_scissor_mode()

    # Thin scrollbar indicator when list overflows
    if self._max_scroll_y > 1.0:
      bar_h = max(40.0, list_h * (list_h / total_h))
      bar_y = self._list_rect.y + (self._scroll_y / self._max_scroll_y) * (list_h - bar_h)
      rl.draw_rectangle_rec(rl.Rectangle(self._list_rect.x + self._list_rect.width - 6, bar_y, 6, bar_h), rl.Color(130, 140, 155, 190))

  @staticmethod
  def _draw_btn_text(font: rl.Font, text: str, rect: rl.Rectangle, base_size: int) -> None:
    measured = measure_text_cached(font, text, base_size)
    tx = rect.x + (rect.width - measured.x) / 2
    ty = rect.y + (rect.height - measured.y) / 2
    rl.draw_text_ex(font, text, rl.Vector2(tx, ty), base_size * FONT_SCALE, 0, rl.WHITE)
