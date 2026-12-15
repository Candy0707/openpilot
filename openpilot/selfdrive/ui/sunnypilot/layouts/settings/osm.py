"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import datetime
import os
import platform
import requests
import threading
from pathlib import Path
from time import monotonic

from openpilot.common.params import Params
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.selfdrive.ui.layouts.settings.software import time_ago
from openpilot.common.hardware.hw import Paths
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.list_view import text_item
from openpilot.system.ui.widgets.scroller_tici import Scroller

from openpilot.system.ui.sunnypilot.lib.utils import NoElideButtonAction
from openpilot.system.ui.sunnypilot.widgets.list_view import ListItemSP, multiple_button_item_sp, toggle_item_sp
from openpilot.system.ui.sunnypilot.widgets.tree_dialog import TreeFolder, TreeNode, TreeOptionDialog
from openpilot.system.ui.sunnypilot.widgets.progress_bar import progress_item

MAP_PATH = Path(Paths.mapd_root()) / "offline"
E2E_PATH = Path(Paths.mapd_root()) / "e2e"   # 動態E2E 的號誌＋道路資料（sunnypilot/osm_e2e/data.py）

# 動態E2E（OSM 號誌判定）comma 端（2026-12-15）
E2E_DESC = tr_noop("Before traffic signals, pedestrian signals and railway crossings mapped in OpenStreetMap, switch to " +
                   "end-to-end (E2E) longitudinal control, and hand back after passing them. Uses this device's GPS fused " +
                   "with the vehicle sensors (EKF), including altitude to tell elevated roads from surface roads. " +
                   "No camera signal detection. Taiwan only. Not active at 80 km/h or faster (90 km/h for signals on " +
                   "provincial roads). Works together with opview: E2E if either asks for it.")
E2E_DIST_DESC = tr_noop("How far before a signal to switch to E2E, by speed from 40 to 90 km/h. " +
                        "Short: 30 to 150 m, Medium: 40 to 160 m, Long: 50 to 170 m.")
E2E_DATA_DESC = tr_noop("Signal and road data from OpenStreetMap (opview-osm, rebuilt monthly, about 25 MB). " +
                        "CHECK downloads the latest version now.")
E2E_AUTO_DESC = tr_noop("Check for new signal data every time the car is turned on. Only downloads when a newer version exists.")
E2E_CODE_TEXT = {
  "up_to_date": tr_noop("Latest version"),
  "updated": tr_noop("Updated to latest version"),
  "no_release": tr_noop("No release from the update source"),
  "bad_repo": tr_noop("Invalid update source"),
  "http_error": tr_noop("Connection failed"),
  "bad_meta": tr_noop("Invalid update info"),
  "size_mismatch": tr_noop("Incomplete download, kept old data"),
  "sha_mismatch": tr_noop("Checksum mismatch, kept old data"),
  "bad_format": tr_noop("Invalid data, kept old data"),
  "no_space": tr_noop("Not enough storage"),
  "net_error": tr_noop("No network or timed out"),
  "cleared": tr_noop("Deleted"),
}


class OSMLayout(Widget):
  def __init__(self):
    super().__init__()
    self._current_percent = 0
    self._last_map_size_update = 0
    self._mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else ui_state.params
    self._initialize_items()
    self._update_map_size()
    self._progress.set_visible(False)
    self._state_btn.set_visible(False)
    self._mapd_version.action_item.set_text(ui_state.params.get("MapdVersion") or "Loading...")
    self._update_e2e_labels()
    self._scroller = Scroller(self.items, line_separator=True, spacing=0)

  def _initialize_items(self):
    self._mapd_version = text_item(tr("Mapd Version"), lambda: ui_state.params.get("MapdVersion") or "Loading...")
    self._delete_maps_btn = ListItemSP(tr("Downloaded Maps"), action_item=NoElideButtonAction(tr("DELETE"), enabled=True), callback=self._delete_maps)
    self._progress = progress_item(tr("Downloading Map"))
    self._update_btn = ListItemSP(tr("Database Update"), action_item=NoElideButtonAction(tr("CHECK"), enabled=True), callback=self._update_db)
    self._country_btn = ListItemSP(tr("Country"), action_item=NoElideButtonAction(tr("SELECT"), enabled=True), callback=lambda: self._select_region("Country"))
    self._state_btn = ListItemSP(tr("State"), action_item=NoElideButtonAction(tr("SELECT"), enabled=True), callback=lambda: self._select_region("State"))

    # 動態E2E（OSM 號誌判定）comma 端
    self._e2e_toggle = toggle_item_sp(tr("Dynamic E2E (OSM Signals)"), tr(E2E_DESC), param="OsmE2eEnabled")
    self._e2e_dist = multiple_button_item_sp(tr("Signal E2E Switch Distance"), tr(E2E_DIST_DESC),
                                             buttons=[tr("Short"), tr("Medium"), tr("Long")], param="OsmE2eEnterProfile",
                                             button_width=255)
    self._e2e_data_btn = ListItemSP(tr("Signal Data"), description=tr(E2E_DATA_DESC),
                                    action_item=NoElideButtonAction(tr("CHECK"), enabled=True), callback=self._e2e_check)
    self._e2e_auto = toggle_item_sp(tr("Auto Update Signal Data"), tr(E2E_AUTO_DESC), param="OsmE2eAutoUpdate")

    self.items = [self._mapd_version, self._delete_maps_btn, self._progress, self._update_btn, self._country_btn, self._state_btn,
                  self._e2e_toggle, self._e2e_dist, self._e2e_data_btn, self._e2e_auto]

  def _show_confirm(self, msg, confirm_text, func):
    gui_app.push_widget(ConfirmDialog(msg, confirm_text, callback=lambda res: func() if res == DialogResult.CONFIRM else None))

  def _e2e_check(self):
    ui_state.params.put_bool("OsmE2eUpdateNow", True)
    self._e2e_data_btn.action_item.set_enabled(False)
    self._e2e_data_btn.action_item.set_value(tr("Checking..."))

  def _update_e2e_labels(self):
    # 資料日期 / 最後檢查 / 狀態（mapd_manager 的 OsmE2eUpdater 寫參數）
    info = ui_state.params.get("OsmE2eDataInfo")
    status = ui_state.params.get("OsmE2eStatus")
    state = status.get("state") if isinstance(status, dict) else None
    code = status.get("code") if isinstance(status, dict) else None
    busy = state in ("checking", "downloading") or ui_state.params.get_bool("OsmE2eUpdateNow")
    if state == "downloading":
      value = tr("Downloading {}%").format(int(status.get("progress") or 0))
    elif busy:
      value = tr("Checking...")
    else:
      parts = []
      osm_t = info.get("osm_time") if isinstance(info, dict) else None
      parts.append(tr("OSM {}").format(datetime.datetime.fromtimestamp(float(osm_t)).strftime("%Y-%m-%d")) if osm_t
                   else tr("Not downloaded"))
      last = ui_state.params.get("OsmE2eLastCheck")
      if last:
        try:
          parts.append(tr("Last checked {}").format(time_ago(datetime.datetime.fromtimestamp(float(last), tz=datetime.UTC))))
        except (ValueError, TypeError):
          pass
      # 最近一次檢查的結果（已是最新版 / 已更新為最新版 / 錯誤原因），顯示到下次檢查
      if state in ("idle", "error") and code in E2E_CODE_TEXT:
        parts.append(tr(E2E_CODE_TEXT[code]))
      value = " | ".join(parts)   # 只用 ASCII 分隔（字型只載入翻譯檔裡出現的字元）
    self._e2e_data_btn.action_item.set_value(value)
    self._e2e_data_btn.action_item.set_enabled(not busy)
    self._e2e_dist.set_visible(ui_state.params.get_bool("OsmE2eEnabled"))

  def calculate_size(self):
    total_size = 0
    directories_to_scan = [str(p) for p in (MAP_PATH, E2E_PATH) if p.exists()]
    while directories_to_scan:
      try:
        for entry in os.scandir(directories_to_scan.pop()):
          if entry.is_file():
            total_size += entry.stat().st_size
          elif entry.is_dir():
            directories_to_scan.append(entry.path)
      except OSError:
        pass
    self._delete_maps_btn.action_item.set_value(f"{total_size / 1024 ** 2:.2f} MB" if total_size < 1024 ** 3 else f"{total_size / 1024 ** 3:.2f} GB")

  def _update_map_size(self):
    threading.Thread(target=self.calculate_size, daemon=True).start()

  def _on_confirm_delete_maps(self):
    ui_state.params.put_bool("Mapd_ClearCache", True)
    self._delete_maps_btn.action_item.set_enabled(True)
    self._delete_maps_btn.action_item.set_text(tr("DELETE"))
    self._update_map_size()

  def _delete_maps(self):
    self._show_confirm(tr("This will delete ALL downloaded maps\n\nAre you sure you want to delete all maps?"),
                       tr("Yes, delete all maps"), self._on_confirm_delete_maps)

  def _update_db(self):
    self._show_confirm(tr("This will start the download process and it might take a while to complete."), tr("Start Download"),
                       lambda: ui_state.params.put_bool("OsmDbUpdatesCheck", True))

  def _select_region(self, region_type):
    is_country = region_type == "Country"
    btn = self._country_btn if is_country else self._state_btn
    btn.action_item.set_enabled(False)
    btn.action_item.set_text(tr("FETCHING..."))
    threading.Thread(target=self._do_select_region, args=(region_type, btn)).start()

  def _handle_region_selection(self, region_type, locations, key, res, ref):
    if res != DialogResult.CONFIRM or not ref:
      if region_type == "State" and res == DialogResult.CANCEL:
        if ui_state.params.get("OsmLocationName") == "US" and not ui_state.params.get("OsmStateName"):
          ui_state.params.remove("OsmLocationName")
          ui_state.params.remove("OsmLocationTitle")
          ui_state.params.remove("OsmLocal")
          self._update_labels()
      return

    if region_type == "Country":
      ui_state.params.put_bool("OsmLocal", True)
      ui_state.params.remove("OsmStateName")
      ui_state.params.remove("OsmStateTitle")

    ui_state.params.put(f"{key}Name", ref)
    name = next((n.data['display_name'] for n in locations if n.ref == ref), ref)
    ui_state.params.put(f"{key}Title", name)

    if ref == "US" and region_type == "Country":
      self._select_region("State")
    else:
      self._update_db()

  def _do_select_region(self, region_type, btn):
    base_url = "https://raw.githubusercontent.com/pfeiferj/openpilot-mapd/main/"
    url = base_url + ("nation_bounding_boxes.json" if region_type == "Country" else "us_states_bounding_boxes.json")
    try:
      data = requests.get(url, timeout=10).json()
      locations = sorted([TreeNode(ref=k, data={'display_name': v['full_name']}) for k, v in data.items()], key=lambda n: n.data['display_name'])
    except Exception:
      locations = []

    if region_type == "State":
      locations.insert(0, TreeNode(ref="All", data={'display_name': tr("All states (~6.0 GB)")}))

    btn.action_item.set_enabled(True)
    btn.action_item.set_text(tr("SELECT"))

    key = "OsmLocation" if region_type == "Country" else "OsmState"
    current = ui_state.params.get(f"{key}Name") or ""

    dialog = TreeOptionDialog(tr(f"Select {region_type}"), [TreeFolder(folder="", nodes=locations)], current_ref=current, search_prompt="Perform a search")
    dialog.on_exit = lambda res: self._handle_region_selection(region_type, locations, key, res, dialog.selection_ref)
    gui_app.push_widget(dialog)

  def _update_labels(self):
    downloading = bool(self._mem_params.get("OSMDownloadLocations"))
    self._country_btn.set_enabled(not downloading)
    self._state_btn.set_enabled(not downloading)
    self._state_btn.set_visible(ui_state.params.get("OsmLocationName") == "US")
    self._update_btn.set_visible(bool(ui_state.params.get("OsmLocationName")))

    self._country_btn.action_item.set_value(ui_state.params.get("OsmLocationTitle") or "")
    self._state_btn.action_item.set_value(ui_state.params.get("OsmStateTitle") or "")

    pending = ui_state.params.get_bool("OsmDbUpdatesCheck")
    if downloading or pending:
      if downloading:
        device._reset_interactive_timeout()
        self._update_map_size()
      self._progress.set_visible(True)
      progress = ui_state.params.get("OSMDownloadProgress")
      total = progress.get('total_files', 0) if progress else 0
      done = progress.get('downloaded_files', 0) if progress else 0
      failed = total > 0 and not downloading and done < total

      if total > 0:
        progress_perc = max(0.0, min(100.0, (done / total) * 100.0))
      else:
        progress_perc = 0.0

      if failed:
        text = "0% - Downloading Maps"
        btn_text = tr("Error: Invalid download. Retry.")
        self._current_percent = 0.0
      elif total > 0 and downloading:
        self._current_percent = progress_perc
        perc_int = int(progress_perc)
        text = f"{perc_int}% - Downloading Maps"
        btn_text = f"{done}/{total} ({perc_int}%)"
      else:
        self._current_percent = 0.0
        text = "0% - Downloading Maps"
        btn_text = tr("Downloading Maps...")

      self._progress.action_item.update(self._current_percent, text, show_progress=total > 0 and downloading and not failed)
      self._update_btn.action_item.set_enabled(not downloading)  # TODO-SP: introduce CANCEL database download with mapd
      self._update_btn.action_item.set_value(btn_text)
      self._country_btn.action_item.set_enabled(not downloading)
      self._state_btn.action_item.set_enabled(not downloading)
      self._delete_maps_btn.action_item.set_enabled(not downloading)
    else:
      self._progress.set_visible(False)
      self._update_btn.action_item.set_enabled(True)
      self._country_btn.action_item.set_enabled(True)
      self._state_btn.action_item.set_enabled(True)
      self._delete_maps_btn.action_item.set_enabled(True)

      ts = ui_state.params.get("OsmDownloadedDate")
      dt: datetime.datetime | None = None

      if ts:
        try:
          ts_f = float(ts)
          if ts_f > 0:
            dt = datetime.datetime.fromtimestamp(ts_f, tz=datetime.UTC)
        except (ValueError, TypeError):
          dt = None

      formatted = time_ago(dt)
      self._update_btn.action_item.set_value(tr("Last checked {}").format(formatted))

  def show_event(self):
    self._scroller.show_event()

  def _update_state(self):
    now = monotonic()
    if now - self._last_map_size_update >= 1.0:
      self._last_map_size_update = now
      self._update_labels()
      self._update_e2e_labels()

  def _render(self, rect):
    self._scroller.render(rect)
