"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from __future__ import annotations

import threading
import time
from collections.abc import Callable

import raylib_nb as rl
from msgq.visionipc import VisionIpcClient
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.ui.onroad.augmented_road_view import AugmentedRoadView
from openpilot.selfdrive.ui.sunnypilot.onroad.replay_overlay import ReplayOverlay
from openpilot.selfdrive.ui.sunnypilot.replay.controller import (
  ReplayController,
  ReplayOptions,
  ReplayRouteInfo,
)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import MousePos
from openpilot.system.ui.widgets import Widget

SUPPORTED_STREAMS = (
  VisionStreamType.VISION_STREAM_NARROW_ROAD,
  VisionStreamType.VISION_STREAM_WIDE_ROAD,
  VisionStreamType.VISION_STREAM_CABIN,
)


class ReplayLayout(Widget):
  """Hosts AugmentedRoadView + ReplayOverlay + ReplayController cleanly isolated from real ONROAD."""

  def __init__(self, road_view: AugmentedRoadView | None = None):
    super().__init__()
    self._controller = ReplayController()
    self._road_view = road_view if road_view is not None else AugmentedRoadView()
    self._overlay = ReplayOverlay()
    self._on_exit_callback: Callable[[], None] | None = None
    self._pending_stream: VisionStreamType | None = None
    self._last_stream_probe_t: float = 0.0
    self._reloading: bool = False
    self._pending_relaunch: tuple[ReplayRouteInfo, ReplayOptions, int] | None = None

    self._overlay.set_callbacks(
      on_exit=self._handle_exit,
      on_toggle_pause=self._controller.toggle_pause,
      on_seek=self._controller.seek,
      on_seek_rel=self._controller.seek_relative,
      on_cycle_speed=self._controller.cycle_speed,
      on_cycle_camera=self._cycle_camera,
    )

  def set_exit_callback(self, callback: Callable[[], None]) -> None:
    self._on_exit_callback = callback

  @property
  def is_active(self) -> bool:
    return ui_state.replay_active

  def start_replay(self, route: ReplayRouteInfo, options: ReplayOptions) -> bool:
    ui_state.replay_active = True
    self._pending_stream = None
    self._reloading = False
    self._pending_relaunch = None
    self._road_view.set_replay_mode(True)
    self._overlay.show()
    # Start from road stream; user can cycle loaded or on-demand streams via overlay
    self._road_view.switch_stream(VisionStreamType.VISION_STREAM_NARROW_ROAD)
    ok = self._controller.start(route, options)
    if not ok:
      self._overlay.show()
    return ok

  def stop_replay(self) -> None:
    self._pending_stream = None
    self._reloading = False
    self._pending_relaunch = None
    if self._controller.is_running or ui_state.replay_active:
      self._reset_road_view_state()
      self._controller.stop(wait=False)
      ui_state.replay_active = False
      self._road_view.set_replay_mode(False)

  def _handle_exit(self) -> None:
    self.stop_replay()
    if self._on_exit_callback:
      self._on_exit_callback()

  def _reset_road_view_state(self) -> None:
    """Release current VisionBuf reference before stopping/restarting tools/replay."""
    self._road_view.frame = None
    self._road_view._switching = False
    self._road_view._target_client = None
    self._road_view._target_stream_type = None
    self._road_view.available_streams.clear()

  def _refresh_live_streams(self, force: bool = False) -> set[VisionStreamType]:
    """Re-query VisionIpc available streams directly (does not depend on old client.is_connected())."""
    if self._reloading or self._pending_relaunch is not None or not self._controller.status.connected:
      return self._road_view.available_streams
    now = time.monotonic()
    if not force and (now - self._last_stream_probe_t) < 0.5:
      return self._road_view.available_streams
    self._last_stream_probe_t = now
    try:
      live = {VisionStreamType(s) for s in VisionIpcClient.available_streams("camerad", block=False)}
      if live:
        self._road_view.available_streams = live
    except Exception:
      pass
    return self._road_view.available_streams

  def _route_camera_streams(self) -> list[VisionStreamType]:
    """Return ordered list of camera streams that exist on the active route."""
    route = self._controller.active_route
    streams: list[VisionStreamType] = [VisionStreamType.VISION_STREAM_NARROW_ROAD]
    if route is not None:
      if route.has_ecam or route.is_demo:
        streams.append(VisionStreamType.VISION_STREAM_WIDE_ROAD)
      if route.has_dcam or route.is_demo:
        streams.append(VisionStreamType.VISION_STREAM_CABIN)
    # Also include any live stream reported by VisionIpc
    for s in SUPPORTED_STREAMS:
      if s in self._road_view.available_streams and s not in streams:
        streams.append(s)
    return streams

  def _cycle_camera(self) -> None:
    if self._reloading:
      return
    live = self._refresh_live_streams(force=True)
    candidates = self._route_camera_streams()
    if len(candidates) <= 1:
      return

    current = self._pending_stream or self._road_view.stream_type
    try:
      idx = candidates.index(current)
      next_stream = candidates[(idx + 1) % len(candidates)]
    except ValueError:
      next_stream = candidates[0]

    # Fast path: stream is already published by tools/replay -> switch instantaneously
    if next_stream in live:
      self._pending_stream = None
      self._road_view.switch_stream(next_stream)
      return

    # On-demand path: enable the requested camera and relaunch tools/replay at current timestamp in background
    route = self._controller.active_route
    if route is None:
      return
    opts = ReplayOptions(
      load_wide_road=self._controller.active_options.load_wide_road or (next_stream == VisionStreamType.VISION_STREAM_WIDE_ROAD),
      load_cabin=self._controller.active_options.load_cabin or (next_stream == VisionStreamType.VISION_STREAM_CABIN),
      use_qcam=self._controller.active_options.use_qcam,
      no_hw_decoder=self._controller.active_options.no_hw_decoder,
      loop=self._controller.active_options.loop,
      cache_segments=self._controller.active_options.cache_segments,
    )
    resume_sec = max(0, int(self._controller.status.current_sec))
    # Release mmap VisionBuf BEFORE terminating tools/replay to prevent segfaults
    self._reset_road_view_state()
    self._pending_stream = next_stream
    self._reloading = True

    def _stop_then_queue_relaunch() -> None:
      try:
        self._controller.stop(wait=True)
        if ui_state.replay_active:
          # Schedule actual Popen on UI main thread so PR_SET_PDEATHSIG binds to UI main thread
          self._pending_relaunch = (route, opts, resume_sec)
      finally:
        self._reloading = False

    threading.Thread(target=_stop_then_queue_relaunch, daemon=True).start()

  def show_event(self) -> None:
    super().show_event()
    self._road_view.show_event()
    self._overlay.show()

  def hide_event(self) -> None:
    super().hide_event()
    self._road_view.hide_event()

  def _handle_mouse_press(self, mouse_pos: MousePos) -> None:
    if not ui_state.replay_active:
      return
    self._overlay.handle_press(mouse_pos, self._controller.status)

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    if not ui_state.replay_active:
      return
    self._overlay.handle_release(mouse_pos, self._controller.status)

  def _render(self, rect: rl.Rectangle) -> None:
    self._controller.poll()
    self._overlay.update(self._controller.status)
    if not ui_state.replay_active:
      return

    if self._pending_relaunch is not None:
      relaunch_route, relaunch_opts, relaunch_sec = self._pending_relaunch
      self._pending_relaunch = None
      self._controller.start(relaunch_route, relaunch_opts, start_sec=relaunch_sec)

    live = self._refresh_live_streams(force=False)
    if self._pending_stream is not None and not self._reloading and self._pending_stream in live:
      target = self._pending_stream
      self._pending_stream = None
      # Force reconnect target VisionIpcClient to the newly launched tools/replay server
      target_client = getattr(self._road_view, "_clients", {}).get(target)
      if target_client is not None:
        try:
          target_client.connect(False)
        except Exception:
          pass
      self._road_view.switch_stream(target)

    rl.draw_rectangle_rec(rect, rl.BLACK)
    if not self._reloading and self._pending_relaunch is None:
      self._road_view.render(rect)

    can_switch_cam = len(self._route_camera_streams()) > 1
    shown_stream = self._pending_stream or self._road_view.stream_type
    self._overlay.render(rect, self._controller.status, shown_stream, can_switch_cam)
