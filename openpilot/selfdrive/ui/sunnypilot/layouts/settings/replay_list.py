"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from __future__ import annotations

import datetime
from collections.abc import Callable

import raylib_nb as rl
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.sunnypilot.replay.controller import (
  DEMO_ROUTE,
  ReplayOptions,
  ReplayRouteInfo,
  scan_local_routes,
)
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller_tici import Scroller

CARD_BG = rl.Color(28, 30, 36, 255)
CARD_BG_PRESSED = rl.Color(52, 58, 72, 255)
CARD_BORDER = rl.Color(48, 52, 62, 255)
TOGGLE_ON = rl.Color(26, 130, 82, 255)
TOGGLE_OFF = rl.Color(55, 58, 68, 255)
ACCENT_BLUE = rl.Color(42, 98, 210, 255)
TEXT_MUTED = rl.Color(165, 170, 180, 255)


class _RouteCard(Widget):
  def __init__(self, route: ReplayRouteInfo):
    super().__init__()
    self.route = route
    self.rect.height = 132
    # Store rendered screen-space rect for parent hit-testing (same pattern as SettingsLayoutSP NavButton)
    self.last_rect = rl.Rectangle(0, 0, 0, 0)

    # Pre-format strings once on creation to avoid per-frame formatting under software rendering
    if route.is_demo:
      self._title = tr("Demo Route") + f" ({DEMO_ROUTE.split('/')[1]})"
      self._subtitle = tr("Stream comma demo route (requires Wi-Fi)")
    else:
      self._title = route.route_name
      dt_str = datetime.datetime.fromtimestamp(route.latest_mtime).strftime("%Y-%m-%d %H:%M") if route.latest_mtime else ""
      mins = max(1, route.duration_approx_sec // 60)
      self._subtitle = f"{dt_str}  •  {route.segment_count} seg (~{mins}m)  •  {route.camera_badges}"

  def _render(self, rect: rl.Rectangle) -> None:
    self.last_rect = rl.Rectangle(rect.x, rect.y, rect.width, rect.height)
    pressed = (
      rl.is_mouse_button_down(rl.MouseButton.MOUSE_BUTTON_LEFT)
      and rl.check_collision_point_rec(rl.get_mouse_position(), rect)
    )
    rl.draw_rectangle_rec(rect, CARD_BG_PRESSED if pressed else CARD_BG)
    rl.draw_rectangle_lines_ex(rect, 2, CARD_BORDER)

    font_bold = gui_app.font(FontWeight.BOLD)
    font_norm = gui_app.font(FontWeight.NORMAL)

    rl.draw_text_ex(font_bold, self._title, rl.Vector2(rect.x + 28, rect.y + 22), 38 * FONT_SCALE, 0, rl.WHITE)
    rl.draw_text_ex(font_norm, self._subtitle, rl.Vector2(rect.x + 28, rect.y + 76), 28 * FONT_SCALE, 0, TEXT_MUTED)

    play_rect = rl.Rectangle(rect.x + rect.width - 170, rect.y + 28, 142, 76)
    rl.draw_rectangle_rec(play_rect, TOGGLE_ON)
    lbl = tr("Play")
    lbl_size = measure_text_cached(font_bold, lbl, 32)
    rl.draw_text_ex(
      font_bold,
      lbl,
      rl.Vector2(play_rect.x + (play_rect.width - lbl_size.x) / 2, play_rect.y + (play_rect.height - lbl_size.y) / 2),
      32 * FONT_SCALE,
      0,
      rl.WHITE,
    )


class ReplayListLayout(Widget):
  """Settings panel listing local routes under /data/media/0/realdata using native Scroller."""

  def __init__(self):
    super().__init__()
    self._options = ReplayOptions()
    self._on_start_replay: Callable[[ReplayRouteInfo, ReplayOptions], None] | None = None
    self._routes: list[ReplayRouteInfo] = []
    self._cards: list[_RouteCard] = []
    self._scroller = Scroller([], spacing=16, line_separator=False, pad_end=True)

    self._status_msg: str = ""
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
    self._status_msg = ""
    self.refresh_routes()

  def refresh_routes(self) -> None:
    self._routes = scan_local_routes()
    self._cards = []
    # Rebuild scroller with fresh route cards + demo route entry at the bottom
    self._scroller = Scroller([], spacing=16, line_separator=False, pad_end=True)
    for route in self._routes:
      card = _RouteCard(route)
      self._cards.append(card)
      self._scroller.add_widget(card)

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
    demo_card = _RouteCard(demo)
    self._cards.append(demo_card)
    self._scroller.add_widget(demo_card)
    self._scroller.show_event()

  def _handle_select_route(self, route: ReplayRouteInfo) -> None:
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

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    pt = rl.Vector2(mouse_pos.x, mouse_pos.y)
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

    # Hit-test cards via parent handler with Scroller.scroll_panel.is_touch_valid()
    # (exact same pattern as SettingsLayoutSP._handle_mouse_release)
    if rl.check_collision_point_rec(pt, self._list_rect) and self._scroller.scroll_panel.is_touch_valid():
      for card in self._cards:
        if rl.check_collision_point_rec(pt, card.last_rect):
          self._handle_select_route(card.route)
          return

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

    # Route list scroller
    list_y = pill_y + pill_h + 24
    self._list_rect = rl.Rectangle(rect.x, list_y, rect.width, max(100.0, rect.height - (list_y - rect.y)))
    self._scroller.render(self._list_rect)

  @staticmethod
  def _draw_btn_text(font: rl.Font, text: str, rect: rl.Rectangle, base_size: int) -> None:
    measured = measure_text_cached(font, text, base_size)
    tx = rect.x + (rect.width - measured.x) / 2
    ty = rect.y + (rect.height - measured.y) / 2
    rl.draw_text_ex(font, text, rl.Vector2(tx, ty), base_size * FONT_SCALE, 0, rl.WHITE)