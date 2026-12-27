"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import datetime
import json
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
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.list_view import text_item
from openpilot.system.ui.widgets.scroller_tici import Scroller

from openpilot.system.ui.sunnypilot.lib.utils import NoElideButtonAction
from openpilot.system.ui.sunnypilot.widgets.list_view import ListItemSP
from openpilot.system.ui.sunnypilot.widgets.tree_dialog import TreeFolder, TreeNode, TreeOptionDialog
from openpilot.system.ui.sunnypilot.widgets.progress_bar import progress_item

MAP_PATH = Path(Paths.mapd_root()) / "offline"
OSM_MAPD_BIN_DIR = MAP_PATH / "bin"
OSM_MAPD_REGIONS_PATH = MAP_PATH / "config" / "regions.json"

OSM_MAPD_COMPONENTS = (
  ("roads", tr("Roads")),
  ("ground", tr("Ground")),
  ("cameras", tr("Cameras")),
)


def _format_size(size_bytes: int) -> str:
  if size_bytes >= 1024 ** 3:
    return f"{size_bytes / 1024 ** 3:.2f} GB"
  return f"{size_bytes / 1024 ** 2:.2f} MB"


class OSMLayout(Widget):
  def __init__(self):
    super().__init__()
    self._current_percent = 0
    self._last_map_size_update = 0
    self._mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else ui_state.params
    self._last_mapd_version_desc = None
    self._was_clearing = False
    self._was_downloading = False
    self._last_downloaded_date = None
    self._pending_components = None
    self._last_component_snapshot = None
    self._component_items: dict[str, ListItemSP] = {}

    if self._is_osm_mapd() and not ui_state.params.get("OsmLocationName", return_default=True):
      ui_state.params.put("OsmLocationName", "TW")
      ui_state.params.put("OsmLocationTitle", "Taiwan")
      ui_state.params.put_bool("OsmLocal", True)

    self._initialize_items()
    self._update_map_size()
    self._update_component_items()
    self._progress.set_visible(False)
    self._state_btn.set_visible(False)
    self._mapd_version.action_item.set_text(ui_state.params.get("MapdVersion", return_default=True))
    self._scroller = Scroller(self.items, line_separator=True, spacing=0)

  def _is_osm_mapd(self) -> bool:
    try:
      return bool(ui_state.params.get_bool("OsmMapdEnabled", return_default=True))
    except Exception:
      return (ui_state.params.get("MapdVersion") or "").startswith("osm_mapd")

  def _get_mapd_version_description(self) -> str:
    if not self._is_osm_mapd():
      return ""
    dt: datetime.datetime | None = None
    arch = platform.machine().lower()
    bin_name = "osm_mapd-linux-arm64" if arch in ("aarch64", "arm64") else "osm_mapd-linux-amd64"
    for candidate in (OSM_MAPD_BIN_DIR / bin_name, OSM_MAPD_BIN_DIR / "osm_mapd", MAP_PATH / bin_name, MAP_PATH / "osm_mapd"):
      try:
        if candidate.is_file():
          dt = datetime.datetime.fromtimestamp(candidate.stat().st_mtime, tz=datetime.UTC)
          break
      except OSError:
        pass
    if dt is None:
      try:
        raw = ui_state.params.get("OsmMapdLastStatus", return_default=True)
        if raw:
          status = json.loads(raw) if isinstance(raw, (str, bytes)) else raw
          ts = float(status.get("binary_updated_unix_sec", 0)) if isinstance(status, dict) else 0
          if ts > 0:
            dt = datetime.datetime.fromtimestamp(ts, tz=datetime.UTC)
      except Exception:
        pass
    return tr("Updated {}").format(time_ago(dt)) if dt is not None else ""

  def _initialize_items(self):
    initial_desc = self._get_mapd_version_description()
    self._last_mapd_version_desc = initial_desc
    self._mapd_version = text_item(
      tr("Mapd Version"),
      lambda: ui_state.params.get("MapdVersion") or "",
      description=initial_desc,
    )
    self._delete_maps_btn = ListItemSP(tr("Downloaded Maps"), action_item=NoElideButtonAction(tr("DELETE"), enabled=True), callback=self._delete_maps)
    self._progress = progress_item(tr("Downloading Map"))
    self._update_btn = ListItemSP(tr("Database Update"), action_item=NoElideButtonAction(tr("CHECK"), enabled=True), callback=self._update_db)
    self._country_btn = ListItemSP(tr("Country"), action_item=NoElideButtonAction(tr("SELECT"), enabled=True), callback=lambda: self._select_region("Country"))
    self._state_btn = ListItemSP(tr("State"), action_item=NoElideButtonAction(tr("SELECT"), enabled=True), callback=lambda: self._select_region("State"))

    self.items = [self._mapd_version, self._delete_maps_btn, self._progress, self._update_btn, self._country_btn, self._state_btn]

    is_osm_mapd = self._is_osm_mapd()
    for kind, label in OSM_MAPD_COMPONENTS:
      item = ListItemSP(
        tr(f"{label} {{}}").format(""),
        None,
        "",
        True,
        action_item=NoElideButtonAction(tr("CHECK"), enabled=True),
        callback=lambda k=kind: self._update_component(k),
      )
      item.set_visible(is_osm_mapd)
      self._component_items[kind] = item
      self.items.append(item)

  def _show_confirm(self, msg, confirm_text, func):
    gui_app.push_widget(ConfirmDialog(msg, confirm_text, callback=lambda res: func() if res == DialogResult.CONFIRM else None))

  def calculate_size(self):
    total_size = 0
    directories_to_scan = [str(MAP_PATH)] if MAP_PATH.exists() else []
    while directories_to_scan:
      try:
        for entry in os.scandir(directories_to_scan.pop()):
          if entry.is_file():
            total_size += entry.stat().st_size
          elif entry.is_dir():
            directories_to_scan.append(entry.path)
      except OSError:
        pass
    self._delete_maps_btn.action_item.set_value(_format_size(total_size))

  def _scan_components(self) -> None:
    if not self._is_osm_mapd():
      return
    snapshot = {}
    region_title = ui_state.params.get("OsmLocationTitle", return_default=True)
    for kind, _label in OSM_MAPD_COMPONENTS:
      comp_dir = MAP_PATH / kind
      meta = {}
      meta_path = comp_dir / ".meta.json"
      if meta_path.is_file():
        try:
          meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except Exception:
          meta = {}

      total_size = 0
      latest_mtime = 0.0
      first_file = ""
      if comp_dir.is_dir():
        try:
          for entry in os.scandir(comp_dir):
            if entry.is_file() and not entry.name.startswith("."):
              st = entry.stat()
              total_size += st.st_size
              if st.st_mtime > latest_mtime:
                latest_mtime = st.st_mtime
              if not first_file:
                first_file = entry.name
        except OSError:
          pass

      dt: datetime.datetime | None = None
      updated_at = meta.get("updated_at")
      if updated_at:
        try:
          dt = datetime.datetime.fromisoformat(str(updated_at).replace("Z", "+00:00"))
        except ValueError:
          dt = None
      if dt is None and latest_mtime > 0:
        dt = datetime.datetime.fromtimestamp(latest_mtime, tz=datetime.UTC)

      sha256 = str(meta.get("sha256"))
      if not sha256:
        sha_path = comp_dir / ".sha256"
        if sha_path.is_file():
          try:
            sha256 = sha_path.read_text(encoding="utf-8").strip()
          except OSError:
            pass

      name = str(meta.get("filename"))
      commit = str(meta.get("commit"))
      sha_short = sha256[:12] if sha256 else "-"
      size_bytes = total_size if total_size > 0 else int(meta.get("size_bytes") or 0)
      formatted = time_ago(dt) if dt is not None else tr("Never")
      snapshot[kind] = (region_title, formatted, _format_size(size_bytes), name, commit, sha_short)
    self._pending_components = snapshot

  def _apply_pending_components(self):
    snapshot = self._pending_components
    if snapshot is None:
      return
    self._pending_components = None
    if snapshot == self._last_component_snapshot:
      return
    self._last_component_snapshot = snapshot
    for kind, label in OSM_MAPD_COMPONENTS:
      if kind not in snapshot:
        continue
      region_title, formatted, size_str, name, commit, sha_short = snapshot[kind]
      item = self._component_items[kind]
      item.set_title(tr(f"{label} {{}}").format(region_title))
      item.set_description(tr("File Name {}\nCommit {}\nSHA256 {}").format(name, commit, sha_short))
      item.action_item.set_value(tr("Updated {}, Size {}").format(formatted, size_str))

  def _update_map_size(self):
    threading.Thread(target=self.calculate_size, daemon=True).start()

  def _update_component_items(self):
    threading.Thread(target=self._scan_components, daemon=True).start()

  def _on_confirm_delete_maps(self):
    self._was_clearing = True
    ui_state.params.put_bool("Mapd_ClearCache", True)
    self._delete_maps_btn.action_item.set_enabled(True)
    self._delete_maps_btn.action_item.set_text(tr("DELETE"))
    self._update_map_size()

  def _delete_maps(self):
    self._show_confirm(tr("This will delete ALL downloaded maps\n\nAre you sure you want to delete all maps?"),
                       tr("Yes, delete all maps"), self._on_confirm_delete_maps)

  def _start_update(self, kind: str | None = None):
    self._was_downloading = True
    check_kind_path = MAP_PATH / ".check_kind"
    try:
      if kind:
        MAP_PATH.mkdir(parents=True, exist_ok=True)
        check_kind_path.write_text(kind, encoding="utf-8")
      elif check_kind_path.exists():
        check_kind_path.unlink()
    except OSError:
      pass
    ui_state.params.put_bool("OsmDbUpdatesCheck", True)

  def _update_db(self):
    self._show_confirm(tr("This will start the download process and it might take a while to complete."), tr("Start Download"),
                       lambda: self._start_update(None))

  def _update_component(self, kind: str):
    self._show_confirm(tr("This will start the download process and it might take a while to complete."), tr("Start Download"),
                       lambda: self._start_update(kind))

  def _select_region(self, region_type):
    is_country = region_type == "Country"
    btn = self._country_btn if is_country else self._state_btn
    btn.action_item.set_enabled(False)
    btn.action_item.set_text(tr("FETCHING..."))
    threading.Thread(target=self._do_select_region, args=(region_type, btn), daemon=True).start()

  def _handle_region_selection(self, region_type, locations, key, res, ref):
    if res != DialogResult.CONFIRM or not ref:
      if region_type == "State" and res == DialogResult.CANCEL:
        if ui_state.params.get("OsmLocationName", return_default=True) == "US" and not ui_state.params.get("OsmStateName", return_default=True):
          ui_state.params.remove("OsmLocationName")
          ui_state.params.remove("OsmLocationTitle")
          ui_state.params.remove("OsmLocal")
          self._update_labels()
      return

    if region_type == "Country":
      ui_state.params.put_bool("OsmLocal", True)
      ui_state.params.remove("OsmStateName")
      ui_state.params.remove("OsmStateTitle")

    if self._is_osm_mapd() and region_type == "Country" and "-" in ref:
      # 對齊原版 OSM：如 US-CA 拆為 OsmLocationName=US + OsmStateName=CA
      country_code, state_code = ref.split("-", 1)
      name = next((n.data['display_name'] for n in locations if n.ref == ref), ref)
      ui_state.params.put("OsmLocationName", country_code)
      ui_state.params.put("OsmLocationTitle", name)
      ui_state.params.put("OsmStateName", state_code)
      ui_state.params.put("OsmStateTitle", state_code)
      self._update_db()
      return

    ui_state.params.put(f"{key}Name", ref)
    name = next((n.data['display_name'] for n in locations if n.ref == ref), ref)
    ui_state.params.put(f"{key}Title", name)

    if ref == "US" and region_type == "Country" and not self._is_osm_mapd():
      self._select_region("State")
    else:
      self._update_db()

  def _load_osm_mapd_regions(self) -> list[TreeNode]:
    locations: list[TreeNode] = []
    try:
      github_repo = ui_state.params.get("OsmMapdGithubRepo", return_default=True)
    except Exception:
      github_repo = "Candy0707/osm_mapd"
    manifest_url = f"https://github.com/{github_repo}/releases/download/maps-latest/manifest.json"
    try:
      data = requests.get(manifest_url, timeout=10).json()
      for art in data.get("artifacts", []):
        rid = str(art.get("region_id", "")).strip()
        if rid:
          locations.append(TreeNode(ref=rid, data={"display_name": str(art.get("name") or rid)}))
    except Exception:
      pass

    if not locations and OSM_MAPD_REGIONS_PATH.is_file():
      try:
        cfg = json.loads(OSM_MAPD_REGIONS_PATH.read_text(encoding="utf-8"))
        for r in cfg.get("regions", []):
          if r.get("enabled", True) and r.get("id"):
            locations.append(TreeNode(ref=str(r["id"]), data={"display_name": str(r.get("name") or r["id"])}))
      except Exception:
        pass

    return sorted(locations, key=lambda n: n.data["display_name"])

  def _do_select_region(self, region_type, btn):
    if self._is_osm_mapd() and region_type == "Country":
      locations = self._load_osm_mapd_regions()
    else:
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
    current = ui_state.params.get(f"{key}Name", return_default=True)
    if self._is_osm_mapd() and current == "US":
      st = ui_state.params.get("OsmStateName", return_default=True)
      if st and st != "All":
        current = f"US-{st}"

    dialog = TreeOptionDialog(tr(f"Select {region_type}"), [TreeFolder(folder="", nodes=locations)], current_ref=current, search_prompt="Perform a search")
    dialog.on_exit = lambda res: self._handle_region_selection(region_type, locations, key, res, dialog.selection_ref)
    gui_app.push_widget(dialog)

  def _parse_download_progress(self):
    progress = ui_state.params.get("OSMDownloadProgress", return_default=True)
    if isinstance(progress, (str, bytes)):
      try:
        progress = json.loads(progress)
      except Exception:
        progress = None
    return progress if isinstance(progress, dict) else None

  def _update_labels(self):
    is_osm_mapd = self._is_osm_mapd()
    self._mapd_version.action_item.set_text(ui_state.params.get("MapdVersion", return_default=True))
    version_desc = self._get_mapd_version_description()
    if version_desc != self._last_mapd_version_desc:
      self._last_mapd_version_desc = version_desc
      if hasattr(self._mapd_version, "set_description"):
        self._mapd_version.set_description(version_desc)

    clearing = ui_state.params.get_bool("Mapd_ClearCache", return_default=True)
    if clearing:
      self._was_clearing = True
    elif self._was_clearing:
      self._was_clearing = False
      self._update_map_size()
      self._update_component_items()

    progress = self._parse_download_progress()
    total = progress.get('total_files', 0) if progress else 0
    done = progress.get('downloaded_files', 0) if progress else 0
    downloading = bool(self._mem_params.get("OSMDownloadLocations", return_default=True)) or (is_osm_mapd and progress is not None and total > 0)

    self._country_btn.set_enabled(not downloading)
    self._state_btn.set_enabled(not downloading)
    self._state_btn.set_visible(not is_osm_mapd and ui_state.params.get("OsmLocationName", return_default=True) == "US")
    self._update_btn.set_visible(bool(ui_state.params.get("OsmLocationName", return_default=True)))

    self._country_btn.action_item.set_value(ui_state.params.get("OsmLocationTitle", return_default=True))
    self._state_btn.action_item.set_value(ui_state.params.get("OsmStateTitle", return_default=True))

    pending = ui_state.params.get_bool("OsmDbUpdatesCheck", return_default=True)
    for item in self._component_items.values():
      item.set_visible(is_osm_mapd)
      item.action_item.set_enabled(not (downloading or pending or clearing))

    if downloading or pending:
      self._was_downloading = True
      if downloading:
        device._reset_interactive_timeout()
        self._update_map_size()
      self._progress.set_visible(True)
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
      if self._was_downloading:
        self._was_downloading = False
        self._update_map_size()
        self._update_component_items()

      self._progress.set_visible(False)
      self._update_btn.action_item.set_enabled(True)
      self._country_btn.action_item.set_enabled(True)
      self._state_btn.action_item.set_enabled(True)
      self._delete_maps_btn.action_item.set_enabled(True)

      ts = ui_state.params.get("OsmDownloadedDate", return_default=True)
      if ts != self._last_downloaded_date:
        self._last_downloaded_date = ts
        self._update_map_size()
        self._update_component_items()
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
    self._update_map_size()
    self._update_component_items()

  def _update_state(self):
    self._apply_pending_components()
    now = monotonic()
    if now - self._last_map_size_update >= 1.0:
      self._last_map_size_update = now
      self._update_labels()

  def _render(self, rect):
    self._scroller.render(rect)
