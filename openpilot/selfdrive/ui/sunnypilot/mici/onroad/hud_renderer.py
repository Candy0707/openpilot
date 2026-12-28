"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.onroad.radar_ui import RadarUiRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.osm_map_ui.osm_map import OSM_Map_Renderer

class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicators()
    self._sp_engaged: bool = False

  def _update_state(self) -> None:
    super()._update_state()
    self.live_map_ui._update_state()

    self.blind_spot_indicators.update()

    sp_engaged = ui_state.engaged
    if sp_engaged != self._sp_engaged:
      self._chestnut_fade_time = rl.get_time() if sp_engaged else 0
    self._sp_engaged = sp_engaged

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self.radar_ui.render(rect)
    self.live_map_ui.render(rect)
    self.blind_spot_indicators.render(rect)

  def set_model_renderer(self, model_renderer):
    self.model_renderer = model_renderer
    self.radar_ui = RadarUiRenderer(model_renderer)
    self.live_map_ui = OSM_Map_Renderer(model_renderer)
