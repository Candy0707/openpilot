"""
mici（comma 4）設定：動態E2E（OSM 號誌判定）（2026-12-15）

與 tici / tizi 設定 → OSM 頁同一組參數（sunnypilot/osm_e2e）：
  OsmE2eEnabled、OsmE2eEnterProfile（0 短 / 1 中 / 2 長）、OsmE2eAutoUpdate；「號誌資料」按一下 = OsmE2eUpdateNow（立即檢查更新）
標題由 BigButton 顯示時再翻譯（tr），這裡傳英文 msgid；說明在建立時翻譯。
"""
import datetime

from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigMultiParamToggle, BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller

E2E_DESC_MICI = ("Before traffic signals, pedestrian signals and railway crossings mapped in OpenStreetMap, switch to " +
                 "E2E and hand back after passing them. Uses GPS fused with the vehicle sensors, including altitude for " +
                 "elevated roads. Taiwan only, below 80 km/h.")
DIST_DESC_MICI = "How far before a signal to switch to E2E. Short: 30 to 150 m, Medium: 40 to 160 m, Long: 50 to 170 m."
DATA_DESC_MICI = "Tap to check for new signal data now (about 25 MB)."
AUTO_DESC_MICI = "Check for new signal data every time the car is turned on."


class OsmE2eLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._enable = BigParamControl("dynamic e2e", "OsmE2eEnabled", description=tr(E2E_DESC_MICI))
    self._dist = BigMultiParamToggle("e2e distance", "OsmE2eEnterProfile", ["short", "medium", "long"],
                                     description=tr(DIST_DESC_MICI))
    self._data = BigButton("signal data", "", description=tr(DATA_DESC_MICI))
    self._data.set_click_callback(self._check_now)
    self._auto = BigParamControl("auto update", "OsmE2eAutoUpdate", description=tr(AUTO_DESC_MICI))
    self._scroller.add_widgets([self._enable, self._dist, self._data, self._auto])
    self._last_refresh = 0.

  def _check_now(self):
    ui_state.params.put_bool("OsmE2eUpdateNow", True)
    self._data.set_value(tr("checking..."))

  def show_event(self):
    super().show_event()
    # sunnylink / tici 頁從外部改參數時，回到此頁同步
    self._enable.refresh()
    self._auto.refresh()
    self._dist._load_value()
    self._refresh_value()

  def _refresh_value(self):
    p = ui_state.params
    status = p.get("OsmE2eStatus")
    state = status.get("state") if isinstance(status, dict) else None
    if state == "downloading":
      self._data.set_value(tr("downloading {}%").format(int(status.get("progress") or 0)))
      return
    if state == "checking" or p.get_bool("OsmE2eUpdateNow"):
      self._data.set_value(tr("checking..."))
      return
    info = p.get("OsmE2eDataInfo")
    osm_t = info.get("osm_time") if isinstance(info, dict) else None
    if not osm_t:
      self._data.set_value(tr("not downloaded"))
      return
    value = tr("OSM {}").format(datetime.datetime.fromtimestamp(float(osm_t)).strftime("%Y-%m-%d"))
    code = status.get("code") if isinstance(status, dict) else None
    if state == "error":
      value += " | " + tr("update failed")
    elif code == "up_to_date":
      value += " | " + tr("latest version")
    elif code == "updated":
      value += " | " + tr("updated to latest")
    self._data.set_value(value)

  def _update_state(self):
    super()._update_state()
    now = datetime.datetime.now().timestamp()
    if now - self._last_refresh >= 1.0:
      self._last_refresh = now
      self._refresh_value()
