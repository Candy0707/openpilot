"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from __future__ import annotations

import datetime
import os
import threading
import time
from zoneinfo import ZoneInfo
from collections.abc import Callable

import raylib_nb as rl
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.sunnypilot.replay.controller import (
  DEMO_ROUTE,
  ReplayOptions,
  ReplayRouteInfo,
  delete_local_route,
  scan_local_routes,
)
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller_tici import Scroller



GMT_OFFSET_FILE = "/data/media/0/.replay_gmt_offset"
GMT_MIN_OFFSET = -12
GMT_MAX_OFFSET = 14


def _load_gmt_offset() -> int:
  """Load saved integer GMT offset (hours), or fall back to OS/system timezone offset."""
  try:
    if os.path.isfile(GMT_OFFSET_FILE):
      with open(GMT_OFFSET_FILE, "r", encoding="utf-8") as f:
        val = int(f.read().strip())
      return max(GMT_MIN_OFFSET, min(GMT_MAX_OFFSET, val))
  except (OSError, ValueError):
    pass

  # Fallback to TZ env / openpilot TimeZone param / /etc/localtime
  tz_candidates: list[str] = []
  env_tz = os.environ.get("TZ", "").strip()
  if env_tz:
    tz_candidates.append(env_tz)
  for param_path in ("/data/params/d/TimeZone", "/data/params/d/Timezone", "/data/params/d/SystemTimezone"):
    try:
      if os.path.isfile(param_path):
        with open(param_path, "r", encoding="utf-8") as f:
          val = f.read().strip()
        if val:
          tz_candidates.append(val)
    except OSError:
      pass
  try:
    if os.path.islink("/etc/localtime"):
      target = os.path.realpath("/etc/localtime")
      marker = "/zoneinfo/"
      if marker in target:
        tz_candidates.append(target.split(marker, 1)[1].strip())
  except OSError:
    pass
  for tz_name in tz_candidates:
    try:
      off = datetime.datetime.now(ZoneInfo(tz_name)).utcoffset()
      if off is not None:
        return max(GMT_MIN_OFFSET, min(GMT_MAX_OFFSET, round(off.total_seconds() / 3600)))
    except Exception:
      continue
  try:
    off = datetime.datetime.now().astimezone().utcoffset()
    if off is not None:
      return max(GMT_MIN_OFFSET, min(GMT_MAX_OFFSET, round(off.total_seconds() / 3600)))
  except Exception:
    pass
  return 0


def _save_gmt_offset(offset_hours: int) -> None:
  try:
    with open(GMT_OFFSET_FILE, "w", encoding="utf-8") as f:
      f.write(f"{int(offset_hours)}\n")
  except OSError as e:
    cloudlog.warning(f"Failed to save GMT offset: {e}")


def _gmt_tz(offset_hours: int) -> datetime.timezone:
  return datetime.timezone(datetime.timedelta(hours=int(offset_hours)))


def _format_gmt_label(offset_hours: int) -> str:
  sign = "+" if offset_hours >= 0 else ""
  return f"GMT{sign}{offset_hours}"

CARD_BG = rl.Color(28, 30, 36, 255)
CARD_BG_PRESSED = rl.Color(48, 54, 68, 255)
CARD_BORDER = rl.Color(48, 52, 62, 255)
TOGGLE_ON = rl.Color(26, 130, 82, 255)
TOGGLE_OFF = rl.Color(55, 58, 68, 255)
BTN_DELETE = rl.Color(165, 48, 48, 255)
BTN_CONFIRM = rl.Color(225, 40, 40, 255)
ACCENT_BLUE = rl.Color(42, 98, 210, 255)
TEXT_MUTED = rl.Color(165, 170, 180, 255)

CONFIRM_TIMEOUT_SEC = 4.0


class _RouteCard(Widget):
  def __init__(
    self,
    route: ReplayRouteInfo,
    on_play: Callable[[ReplayRouteInfo], None],
    on_delete: Callable[[ReplayRouteInfo], None],
    list_bounds_fn: Callable[[], rl.Rectangle],
    gmt_offset: int = 0,
  ):
    super().__init__()
    self.route = route
    self._on_play = on_play
    self._on_delete = on_delete
    self._list_bounds_fn = list_bounds_fn
    self.rect.height = 132

    self._confirm_deadline: float = 0.0
    self._play_rect = rl.Rectangle(0, 0, 0, 0)
    self._delete_rect = rl.Rectangle(0, 0, 0, 0)

    # Pre-format strings once to keep software rendering smooth inside Scroller
    if route.is_demo:
      self._title = tr("Demo Route") + f" ({DEMO_ROUTE.split('/')[1]})"
      self._subtitle = tr("Stream comma demo route (requires Wi-Fi)")
    else:
      self._title = route.route_name
      self.update_gmt_offset(gmt_offset)

  def update_gmt_offset(self, gmt_offset: int) -> None:
    if self.route.is_demo:
      return
    tz = _gmt_tz(gmt_offset)
    dt_str = (
      datetime.datetime.fromtimestamp(self.route.latest_mtime, tz=datetime.UTC)
      .astimezone(tz)
      .strftime("%Y-%m-%d %H:%M")
      if self.route.latest_mtime
      else ""
    )
    mins = max(1, self.route.duration_approx_sec // 60)
    self._subtitle = f"{dt_str}  •  {self.route.segment_count} seg (~{mins}m)  •  {self.route.camera_badges}"

  def set_parent_rect(self, parent_rect: rl.Rectangle) -> None:
    super().set_parent_rect(parent_rect)
    self._rect.width = parent_rect.width

  def _is_confirming_delete(self) -> bool:
    return self._confirm_deadline > 0.0 and time.monotonic() < self._confirm_deadline

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    # Uses Widget's native touch event (same mechanism as Refresh/Wide & SettingsLayoutSP).
    # Scroller already sets touch_valid_callback=self.scroll_panel.is_touch_valid.
    pt = rl.Vector2(mouse_pos.x, mouse_pos.y)
    list_rect = self._list_bounds_fn()
    if not rl.check_collision_point_rec(pt, list_rect):
      return

    if rl.check_collision_point_rec(pt, self._play_rect):
      self._confirm_deadline = 0.0
      self._on_play(self.route)
    elif not self.route.is_demo and rl.check_collision_point_rec(pt, self._delete_rect):
      if self._is_confirming_delete():
        self._confirm_deadline = 0.0
        self._on_delete(self.route)
      else:
        # First tap arms confirmation to prevent accidental deletes
        self._confirm_deadline = time.monotonic() + CONFIRM_TIMEOUT_SEC
    elif self._is_confirming_delete():
      self._confirm_deadline = 0.0

  def _render(self, rect: rl.Rectangle) -> None:
    list_rect = self._list_bounds_fn()
    if rect.y + rect.height < list_rect.y or rect.y > list_rect.y + list_rect.height:
      return

    if self._confirm_deadline > 0.0 and time.monotonic() >= self._confirm_deadline:
      self._confirm_deadline = 0.0

    rl.draw_rectangle_rec(rect, CARD_BG_PRESSED if self.is_pressed else CARD_BG)
    rl.draw_rectangle_lines_ex(rect, 2, CARD_BORDER)

    font_bold = gui_app.font(FontWeight.BOLD)
    font_norm = gui_app.font(FontWeight.NORMAL)

    rl.draw_text_ex(font_bold, self._title, rl.Vector2(rect.x + 28, rect.y + 22), 38 * FONT_SCALE, 0, rl.WHITE)
    rl.draw_text_ex(font_norm, self._subtitle, rl.Vector2(rect.x + 28, rect.y + 76), 28 * FONT_SCALE, 0, TEXT_MUTED)

    # Action buttons on the right side: [Delete] [Play]
    btn_h = 76
    btn_y = rect.y + 28
    play_w = 136
    gap = 14

    self._play_rect = rl.Rectangle(rect.x + rect.width - 24 - play_w, btn_y, play_w, btn_h)
    rl.draw_rectangle_rec(self._play_rect, TOGGLE_ON)
    self._draw_centered(font_bold, tr("Play"), self._play_rect, 30)

    if not self.route.is_demo:
      confirming = self._is_confirming_delete()
      del_w = 170 if confirming else 142
      self._delete_rect = rl.Rectangle(self._play_rect.x - gap - del_w, btn_y, del_w, btn_h)
      rl.draw_rectangle_rec(self._delete_rect, BTN_CONFIRM if confirming else BTN_DELETE)
      self._draw_centered(font_bold, tr("Confirm?") if confirming else tr("Delete"), self._delete_rect, 28)
    else:
      self._delete_rect = rl.Rectangle(0, 0, 0, 0)

  @staticmethod
  def _draw_centered(font: rl.Font, text: str, rect: rl.Rectangle, base_size: int) -> None:
    sz = measure_text_cached(font, text, base_size)
    tx = rect.x + (rect.width - sz.x) / 2
    ty = rect.y + (rect.height - sz.y) / 2
    rl.draw_text_ex(font, text, rl.Vector2(tx, ty), base_size * FONT_SCALE, 0, rl.WHITE)


class ReplayListLayout(Widget):
  """Settings panel listing local routes under /data/media/0/realdata using native Scroller."""

  def __init__(self):
    super().__init__()
    self._options = ReplayOptions()
    self._on_start_replay: Callable[[ReplayRouteInfo, ReplayOptions], None] | None = None
    self._routes: list[ReplayRouteInfo] = []
    self._scroller = Scroller([], spacing=16, line_separator=False, pad_end=True)

    self._status_msg: str = ""
    self._pending_refresh: bool = False
    self._scanning: bool = False
    self._scanned_routes: list[ReplayRouteInfo] | None = None
    self._btn_refresh = rl.Rectangle(0, 0, 0, 0)
    self._btn_wide = rl.Rectangle(0, 0, 0, 0)
    self._btn_cabin = rl.Rectangle(0, 0, 0, 0)
    self._btn_qcam = rl.Rectangle(0, 0, 0, 0)
    self._btn_sw = rl.Rectangle(0, 0, 0, 0)
    self._gmt_offset: int = _load_gmt_offset()
    self._cards: list[_RouteCard] = []
    self._btn_gmt_minus = rl.Rectangle(0, 0, 0, 0)
    self._btn_gmt_plus = rl.Rectangle(0, 0, 0, 0)
    self._list_rect = rl.Rectangle(0, 0, 0, 0)

  def set_start_callback(self, callback: Callable[[ReplayRouteInfo, ReplayOptions], None]) -> None:
    self._on_start_replay = callback

  def show_event(self) -> None:
    super().show_event()
    self._status_msg = ""
    self.refresh_routes()

  def refresh_routes(self) -> None:
    """Scan local routes in a background thread so UI never stalls on large realdata folders."""
    if self._scanning:
      return
    self._scanning = True
    self._status_msg = tr("Scanning...")

    def _worker() -> None:
      try:
        found = scan_local_routes()
      except Exception as e:
        cloudlog.warning(f"scan_local_routes failed: {e}")
        found = []
      self._scanned_routes = found
      self._scanning = False

    threading.Thread(target=_worker, daemon=True).start()

  def _apply_scanned_routes(self, routes: list[ReplayRouteInfo]) -> None:
    self._routes = routes
    self._cards = []
    self._scroller = Scroller([], spacing=16, line_separator=False, pad_end=True)
    for route in self._routes:
      card = _RouteCard(
        route,
        self._handle_select_route,
        self._handle_delete_route,
        lambda: self._list_rect,
        gmt_offset=self._gmt_offset,
      )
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
    self._scroller.add_widget(
      _RouteCard(demo, self._handle_select_route, self._handle_delete_route, lambda: self._list_rect)
    )
    self._scroller.show_event()
    if self._status_msg == tr("Scanning..."):
      self._status_msg = ""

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

  def _handle_delete_route(self, route: ReplayRouteInfo) -> None:
    ok, msg = delete_local_route(route)
    self._status_msg = msg
    if ok:
      # Defer rebuilding scroller until next render frame so current loop finishes cleanly
      self._pending_refresh = True

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    pt = rl.Vector2(mouse_pos.x, mouse_pos.y)
    if rl.check_collision_point_rec(pt, self._btn_refresh):
      self.refresh_routes()
      self._status_msg = f"Refreshed ({len(self._routes)})"
    elif rl.check_collision_point_rec(pt, self._btn_wide):
      self._options.load_wide_road = not self._options.load_wide_road
    elif rl.check_collision_point_rec(pt, self._btn_cabin):
      self._options.load_cabin = not self._options.load_cabin
    elif rl.check_collision_point_rec(pt, self._btn_qcam):
      self._options.use_qcam = not self._options.use_qcam
    elif rl.check_collision_point_rec(pt, self._btn_sw):
      self._options.no_hw_decoder = not self._options.no_hw_decoder
    elif rl.check_collision_point_rec(pt, self._btn_gmt_minus):
      self._adjust_gmt_offset(-1)
    elif rl.check_collision_point_rec(pt, self._btn_gmt_plus):
      self._adjust_gmt_offset(1)

  def _adjust_gmt_offset(self, delta: int) -> None:
    new_offset = max(GMT_MIN_OFFSET, min(GMT_MAX_OFFSET, self._gmt_offset + delta))
    if new_offset == self._gmt_offset:
      return
    self._gmt_offset = new_offset
    _save_gmt_offset(new_offset)
    for card in self._cards:
      card.update_gmt_offset(new_offset)
    self._status_msg = _format_gmt_label(new_offset)

  def _render(self, rect: rl.Rectangle) -> None:
    if self._pending_refresh:
      self._pending_refresh = False
      self.refresh_routes()
    if self._scanned_routes is not None:
      routes = self._scanned_routes
      self._scanned_routes = None
      self._apply_scanned_routes(routes)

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

    # Right-aligned GMT +/- timezone adjustment controls
    gmt_btn_w = 68
    gmt_lbl_w = 136
    gmt_gap = 8
    plus_x = rect.x + rect.width - gmt_btn_w
    lbl_x = plus_x - gmt_gap - gmt_lbl_w
    minus_x = lbl_x - gmt_gap - gmt_btn_w

    self._btn_gmt_minus = rl.Rectangle(minus_x, pill_y, gmt_btn_w, pill_h)
    self._btn_gmt_plus = rl.Rectangle(plus_x, pill_y, gmt_btn_w, pill_h)
    gmt_lbl_rect = rl.Rectangle(lbl_x, pill_y, gmt_lbl_w, pill_h)

    rl.draw_rectangle_rec(self._btn_gmt_minus, TOGGLE_OFF)
    rl.draw_rectangle_rec(gmt_lbl_rect, CARD_BG)
    rl.draw_rectangle_lines_ex(gmt_lbl_rect, 2, CARD_BORDER)
    rl.draw_rectangle_rec(self._btn_gmt_plus, TOGGLE_OFF)
    self._draw_btn_text(font_bold, "-", self._btn_gmt_minus, 36)
    self._draw_btn_text(font_bold, _format_gmt_label(self._gmt_offset), gmt_lbl_rect, 28)
    self._draw_btn_text(font_bold, "+", self._btn_gmt_plus, 36)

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