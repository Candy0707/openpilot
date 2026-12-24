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
from openpilot.system.ui.widgets.scroller_tici import Scroller

CARD_BG = rl.Color(28, 30, 36, 255)
CARD_BG_PRESSED = rl.Color(44, 48, 58, 255)
TOGGLE_ON = rl.Color(26, 130, 82, 255)
TOGGLE_OFF = rl.Color(55, 58, 68, 255)
ACCENT_BLUE = rl.Color(42, 98, 210, 255)
TEXT_MUTED = rl.Color(165, 170, 180, 255)

TAP_MAX_MOVE_PX = 25.0


class _RouteCard(Widget):
  def __init__(self, route: ReplayRouteInfo):
    super().__init__()
    self.route = route
    self.rect.height = 132
    # Store screen-space rectangle recorded during Scroller render
    self.last_rect = rl.Rectangle(0, 0, 0, 0)

  def _render(self, rect: rl.Rectangle) -> None:
    self.last_rect = rl.Rectangle(rect.x, rect.y, rect.width, rect.height)
    pressed = (
      rl.is_mouse_button_down(rl.MouseButton.MOUSE_BUTTON_LEFT)
      and rl.check_collision_point_rec(rl.get_mouse_position(), rect)
    )
    rl.draw_rectangle_rounded(rect, 0.14, 8, CARD_BG_PRESSED if pressed else CARD_BG)

    font_bold = gui_app.font(FontWeight.BOLD)
    font_norm = gui_app.font(FontWeight.NORMAL)

    title = self.route.route_name
    if self.route.is_demo:
      title = tr("Demo Route") + f" ({DEMO_ROUTE.split('/')[1]})"

    rl.draw_text_ex(font_bold, title, rl.Vector2(rect.x + 28, rect.y + 22), 38 * FONT_SCALE, 0, rl.WHITE)

    if self.route.is_demo:
      sub = tr("Stream comma demo route (requires Wi-Fi)")
    else:
      dt_str = datetime.datetime.fromtimestamp(self.route.latest_mtime).strftime("%Y-%m-%d %H:%M") if self.route.latest_mtime else ""
      mins = max(1, self.route.duration_approx_sec // 60)
      sub = f"{dt_str}  •  {self.route.segment_count} seg (~{mins}m)  •  {self.route.camera_badges}"

    rl.draw_text_ex(font_norm, sub, rl.Vector2(rect.x + 28, rect.y + 76), 28 * FONT_SCALE, 0, TEXT_MUTED)

    play_rect = rl.Rectangle(rect.x + rect.width - 170, rect.y + 28, 142, 76)
    rl.draw_rectangle_rounded(play_rect, 0.25, 8, TOGGLE_ON)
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
  """Settings panel listing local routes under /data/media/0/realdata for on-device replay."""

  def __init__(self):
    super().__init__()
    self._options = ReplayOptions()
    self._on_start_replay: Callable[[ReplayRouteInfo, ReplayOptions], None] | None = None
    self._routes: list[ReplayRouteInfo] = []
    self._cards: list[_RouteCard] = []
    self._scroller = Scroller([], spacing=16, line_separator=False, pad_end=True)

    self._press_pos: rl.Vector2 | None = None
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

  def _start_route(self, route: ReplayRouteInfo) -> None:
    if not self._on_start_replay:
      print("[REPLAY_UI] ERROR: start callback is not set", flush=True)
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
    print(f"[REPLAY_UI] start route={route.route_name} opts={opts}", flush=True)
    cloudlog.info(f"ReplayListLayout: selected route {route.route_name}")
    self._on_start_replay(route, opts)

  def _handle_tap(self, pt: rl.Vector2) -> None:
    if rl.check_collision_point_rec(pt, self._btn_refresh):
      print("[REPLAY_UI] refresh", flush=True)
      self.refresh_routes()
      return
    if rl.check_collision_point_rec(pt, self._btn_wide):
      self._options.load_wide_road = not self._options.load_wide_road
      print(f"[REPLAY_UI] wide={self._options.load_wide_road}", flush=True)
      return
    if rl.check_collision_point_rec(pt, self._btn_cabin):
      self._options.load_cabin = not self._options.load_cabin
      print(f"[REPLAY_UI] cabin={self._options.load_cabin}", flush=True)
      return
    if rl.check_collision_point_rec(pt, self._btn_qcam):
      self._options.use_qcam = not self._options.use_qcam
      print(f"[REPLAY_UI] qcam={self._options.use_qcam}", flush=True)
      return
    if rl.check_collision_point_rec(pt, self._btn_sw):
      self._options.no_hw_decoder = not self._options.no_hw_decoder
      print(f"[REPLAY_UI] sw_decode={self._options.no_hw_decoder}", flush=True)
      return

    if rl.check_collision_point_rec(pt, self._list_rect):
      for card in self._cards:
        if rl.check_collision_point_rec(pt, card.last_rect):
          self._start_route(card.route)
          return
      print(f"[REPLAY_UI] tap inside list ({pt.x:.0f},{pt.y:.0f}) missed {len(self._cards)} cards", flush=True)

  def _poll_touch(self) -> None:
    # Handle tap detection directly from raylib state so it never depends on Scroller internal touch flags
    if rl.is_mouse_button_pressed(rl.MouseButton.MOUSE_BUTTON_LEFT):
      self._press_pos = rl.get_mouse_position()
    if rl.is_mouse_button_released(rl.MouseButton.MOUSE_BUTTON_LEFT):
      pt = rl.get_mouse_position()
      press = self._press_pos
      self._press_pos = None
      if press is not None:
        dist = math.hypot(pt.x - press.x, pt.y - press.y)
        if dist <= TAP_MAX_MOVE_PX:
          self._handle_tap(pt)

  def _render(self, rect: rl.Rectangle) -> None:
    font_bold = gui_app.font(FontWeight.BOLD)
    font_norm = gui_app.font(FontWeight.NORMAL)

    # Header row
    title = tr("Local Routes") + f" ({len(self._routes)})"
    rl.draw_text_ex(font_bold, title, rl.Vector2(rect.x, rect.y + 12), 46 * FONT_SCALE, 0, rl.WHITE)

    ref_w = 170
    self._btn_refresh = rl.Rectangle(rect.x + rect.width - ref_w, rect.y, ref_w, 68)
    rl.draw_rectangle_rounded(self._btn_refresh, 0.25, 8, ACCENT_BLUE)
    self._draw_btn_text(font_bold, tr("Refresh"), self._btn_refresh, 30)

    # Toggle pills row
    pill_y = rect.y + 84
    pill_h = 62
    gap = 16
    px = rect.x

    pills = [
      ("wide", "Wide", self._options.load_wide_road, 145),
      ("cabin", "Cabin", self._options.load_cabin, 150),
      ("qcam", "QCam", self._options.use_qcam, 150),
      ("sw", "SW Decode", self._options.no_hw_decoder, 210),
    ]
    for key, label, enabled, w in pills:
      r = rl.Rectangle(px, pill_y, w, pill_h)
      rl.draw_rectangle_rounded(r, 0.3, 8, TOGGLE_ON if enabled else TOGGLE_OFF)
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

    # Poll tap after Scroller updates card.last_rect positions
    self._poll_touch()

  @staticmethod
  def _draw_btn_text(font: rl.Font, text: str, rect: rl.Rectangle, base_size: int) -> None:
    measured = measure_text_cached(font, text, base_size)
    tx = rect.x + (rect.width - measured.x) / 2
    ty = rect.y + (rect.height - measured.y) / 2
    rl.draw_text_ex(font, text, rl.Vector2(tx, ty), base_size * FONT_SCALE, 0, rl.WHITE)
