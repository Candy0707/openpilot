"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from __future__ import annotations

from collections.abc import Callable

import raylib_nb as rl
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


class ReplayLayout(Widget):
  """Hosts AugmentedRoadView + ReplayOverlay + ReplayController cleanly isolated from real ONROAD."""

  def __init__(self, road_view: AugmentedRoadView | None = None):
    super().__init__()
    self._controller = ReplayController()
    self._road_view = road_view if road_view is not None else AugmentedRoadView()
    self._overlay = ReplayOverlay()
    self._on_exit_callback: Callable[[], None] | None = None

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
    self._road_view.set_replay_mode(True)
    self._overlay.show()
    # Start from road stream; user can cycle loaded streams via overlay if enabled
    self._road_view.switch_stream(VisionStreamType.VISION_STREAM_NARROW_ROAD)
    ok = self._controller.start(route, options)
    if not ok:
      # Keep overlay visible so user sees the error message until tapping Exit
      self._overlay.show()
    return ok

  def stop_replay(self) -> None:
    if self._controller.is_running or ui_state.replay_active:
      self._controller.stop()
      ui_state.replay_active = False
      self._road_view.set_replay_mode(False)

  def _handle_exit(self) -> None:
    self.stop_replay()
    if self._on_exit_callback:
      self._on_exit_callback()

  def _cycle_camera(self) -> None:
    available = sorted(
      s for s in self._road_view.available_streams
      if s in (
        VisionStreamType.VISION_STREAM_NARROW_ROAD,
        VisionStreamType.VISION_STREAM_WIDE_ROAD,
        VisionStreamType.VISION_STREAM_CABIN,
      )
    )
    if len(available) <= 1:
      return
    try:
      idx = available.index(self._road_view.stream_type)
      next_stream = available[(idx + 1) % len(available)]
    except ValueError:
      next_stream = available[0]
    self._road_view.switch_stream(next_stream)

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

    rl.draw_rectangle_rec(rect, rl.BLACK)
    self._road_view.render(rect)

    can_switch_cam = len([
      s for s in self._road_view.available_streams
      if s in (
        VisionStreamType.VISION_STREAM_NARROW_ROAD,
        VisionStreamType.VISION_STREAM_WIDE_ROAD,
        VisionStreamType.VISION_STREAM_CABIN,
      )
    ]) > 1
    self._overlay.render(rect, self._controller.status, self._road_view.stream_type, can_switch_cam)
