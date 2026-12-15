"""
動態E2E（OSM 號誌判定）—— 道路＋號誌資料下載與自動更新（comma 端，2026-12-15）

來源：GitHub opview-osm（預設 herizon1054/opview-osm，與 opview 手機 App 同一份），每月自動由 Geofabrik taiwan-latest 產生：
  https://github.com/<repo>/releases/latest/download/tw_signals.json   更新資訊（OSM 時間、roads.size、roads.sha256…）
  https://github.com/<repo>/releases/latest/download/tw_roads.bin.gz   道路＋號誌資料（約 25 MB，解壓後約 53 MB）
存放：<mapd 根目錄>/e2e/tw_roads.bin（已解壓，osm_e2ed 用 memmap 直接讀）＋ tw_roads.json（本機資訊）

由 mapd_manager（always_run，每秒）呼叫 OsmE2eUpdater.tick()；實際檢查 / 下載在背景執行緒，不擋 mapd_manager：
  ・手動：OsmE2eUpdateNow = True（設定頁「檢查」、sunnylink）→ 立刻檢查（行駛中也可以）
  ・自動：OsmE2eAutoUpdate = True 時，每次點火（offroad → onroad，含開機時已在 onroad）檢查一次（2026-12-15 改）
          點火後等 IGN_DELAY_S 秒（網路 / 熱點連上）再檢查；沒網路 / 連線失敗每 IGN_RETRY_S 秒重試，同一次點火最多 IGN_MAX_TRIES 次；
          熄火時還沒檢查就取消。有新版才下載（約 25 MB），已是最新只抓 1 KB 的 tw_signals.json
  ・檢查完 OsmE2eStatus.code = up_to_date（已是最新版）/ updated（已更新為最新版）/ 錯誤碼，UI 與 sunnylink 顯示到下次檢查
狀態寫到參數（UI / sunnylink 顯示）：
  OsmE2eStatus   {"state": idle|checking|downloading|error, "code": …, "progress": 0～100, "t": 時間}
  OsmE2eDataInfo {"osm_time", "built_time", "sha256", "size", "ways", "centers", "signals", "downloaded"}（目前本機資料）
  OsmE2eLastCheck 最後一次檢查（epoch 秒，字串）
  OsmE2eDataDesc 給 sunnylink「資訊」欄位看的一行文字（繁體中文）
"""
from __future__ import annotations

import gzip
import hashlib
import json
import os
import re
import shutil
import threading
import time
from datetime import datetime
from pathlib import Path

from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

DEFAULT_REPO = "herizon1054/opview-osm"
ROADS_FILE = "tw_roads.bin"
ROADS_GZ = "tw_roads.bin.gz"
INFO_FILE = "tw_roads.json"
META_FILE = "tw_signals.json"
MAX_GZ_BYTES = 200 * 1024 * 1024
MAX_RAW_BYTES = 600 * 1024 * 1024
IGN_DELAY_S = 100.     # 點火後等網路（熱點 / Wi-Fi 連上、開機程序跑完）
IGN_RETRY_S = 120.     # 沒網路 / 連線失敗後重試間隔
IGN_MAX_TRIES = 3      # 同一次點火最多檢查幾次
RETRY_CODES = ("net_error", "http_error")
FREE_SPACE_FACTOR = 3.5   # 下載 gz ＋ 解壓 ＋ 舊檔
REPO_RE = re.compile(r"^[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+$")

# 狀態碼（UI 依這個顯示翻譯好的文字；sunnylink 用 OsmE2eDataDesc）
CODE_TEXT_ZH = {
  "up_to_date": "已是最新版",
  "updated": "已更新為最新版",
  "no_release": "來源還沒有任何版本",
  "bad_repo": "更新來源格式不對",
  "http_error": "連線失敗",
  "bad_meta": "更新資訊格式不對",
  "size_mismatch": "下載不完整，保留舊資料",
  "sha_mismatch": "檔案驗證失敗，保留舊資料",
  "bad_format": "資料格式不對，保留舊資料",
  "no_space": "儲存空間不足",
  "net_error": "沒有網路或逾時",
  "cleared": "已刪除",
}


def data_dir() -> Path:
  return Path(Paths.mapd_root()) / "e2e"


def roads_path() -> Path:
  return data_dir() / ROADS_FILE


def local_info() -> dict | None:
  p, j = roads_path(), data_dir() / INFO_FILE
  if not p.exists() or not j.exists():
    return None
  try:
    m = json.loads(j.read_text())
    return m if isinstance(m, dict) else None
  except (OSError, ValueError):
    return None


def fmt_day(ts: float | int | None, with_time: bool = False) -> str:
  if not ts:
    return ""
  d = datetime.fromtimestamp(float(ts))
  return d.strftime("%Y-%m-%d %H:%M") if with_time else d.strftime("%Y-%m-%d")


def clear_data(params: Params | None = None) -> None:
  shutil.rmtree(data_dir(), ignore_errors=True)
  params = params or Params()
  for k in ("OsmE2eDataInfo", "OsmE2eLastCheck"):
    params.remove(k)
  params.put("OsmE2eStatus", {"state": "idle", "code": "cleared", "progress": 0, "t": int(time.time())})
  params.put("OsmE2eDataDesc", "尚未下載號誌資料")


def describe(info: dict | None, last_check: float | None, status: dict | None) -> str:
  """sunnylink 資訊欄位用的一行繁體中文"""
  parts = [f"OSM {fmt_day(info.get('osm_time'))}" if info else "尚未下載號誌資料"]
  if last_check:
    parts.append(f"最後檢查 {fmt_day(last_check, True)}")
  if status:
    st, code = status.get("state"), status.get("code")
    if st == "checking":
      parts.append("檢查中…")
    elif st == "downloading":
      parts.append(f"下載中 {int(status.get('progress') or 0)}%")
    elif code in CODE_TEXT_ZH:
      parts.append(CODE_TEXT_ZH[code])
  return "・".join(parts)


class _Fail(Exception):
  def __init__(self, code: str, detail: str = ""):
    super().__init__(f"{code} {detail}")
    self.code = code


class OsmE2eUpdater:
  def __init__(self, params: Params | None = None):
    self.params = params or Params()
    self._thread: threading.Thread | None = None
    self._init_done = False
    # 點火檢查
    self._was_onroad = False
    self._ign_pending = False
    self._ign_next = 0.
    self._ign_tries = 0
    self._ign_running = False

  # ---------------------------------------------------------------- 狀態
  def _status(self, state: str, code: str = "", progress: float = 0.) -> None:
    st = {"state": state, "code": code, "progress": int(progress), "t": int(time.time())}
    self.params.put("OsmE2eStatus", st)
    last = self.params.get("OsmE2eLastCheck")
    self.params.put("OsmE2eDataDesc", describe(local_info(), float(last) if last else None, st))

  def _sync_info(self) -> None:
    info = local_info()
    if info:
      self.params.put("OsmE2eDataInfo", info)
    else:
      self.params.remove("OsmE2eDataInfo")
    last = self.params.get("OsmE2eLastCheck")
    st = self.params.get("OsmE2eStatus")
    if isinstance(st, dict) and st.get("state") in ("checking", "downloading"):
      st = {"state": "idle", "code": "", "progress": 0, "t": int(time.time())}   # 上次檢查到一半就重開機
      self.params.put("OsmE2eStatus", st)
    self.params.put("OsmE2eDataDesc", describe(info, float(last) if last else None, st if isinstance(st, dict) else None))

  @property
  def busy(self) -> bool:
    return self._thread is not None and self._thread.is_alive()

  # ---------------------------------------------------------------- 每秒
  def tick(self, onroad: bool, now: float | None = None) -> None:
    now = time.monotonic() if now is None else now
    if not self._init_done:
      self._init_done = True
      self._sync_info()
    # 點火（offroad → onroad；開機時已在 onroad 也算一次）
    if onroad and not self._was_onroad:
      self._ign_pending = self.params.get_bool("OsmE2eAutoUpdate")
      self._ign_tries = 0
      self._ign_next = now + IGN_DELAY_S
    elif not onroad and self._was_onroad:
      self._ign_pending = False     # 熄火了還沒檢查 → 取消，等下次點火
    self._was_onroad = onroad
    if self.busy:
      return
    if self.params.get_bool("OsmE2eUpdateNow"):
      self.params.put_bool("OsmE2eUpdateNow", False)
      self._start(ignition=False)
      return
    if self._ign_pending and now >= self._ign_next:
      self._ign_pending = False
      if self.params.get_bool("OsmE2eAutoUpdate"):
        self._ign_tries += 1
        self._start(ignition=True)

  def _start(self, ignition: bool) -> None:
    self._ign_running = ignition
    self._thread = threading.Thread(target=self._run, name="osm_e2e_update", daemon=True)
    self._thread.start()

  def _run(self) -> None:
    code = "net_error"
    try:
      code = self.check()
      self.params.put("OsmE2eLastCheck", str(int(time.time())))
      self._sync_info()
      self._status("idle", code, 100)
      cloudlog.info(f"osm_e2e: 資料檢查完成 {code}（{'點火' if self._ign_running else '手動'}）")
    except _Fail as e:
      code = e.code
      if e.code not in RETRY_CODES:
        self.params.put("OsmE2eLastCheck", str(int(time.time())))
      self._status("error", e.code)
      cloudlog.warning(f"osm_e2e: 資料更新失敗 {e}")
    except Exception as e:
      self._status("error", "net_error")
      cloudlog.exception(f"osm_e2e: 資料更新例外 {e}")
    finally:
      # 點火檢查碰到沒網路 / 連線失敗：同一次點火內稍後重試（熄火會在 tick 取消）
      if self._ign_running and code in RETRY_CODES and self._ign_tries < IGN_MAX_TRIES and self._was_onroad:
        self._ign_next = time.monotonic() + IGN_RETRY_S
        self._ign_pending = True
      self._ign_running = False

  # ---------------------------------------------------------------- 檢查 / 下載
  def check(self) -> str:
    import requests
    repo = (self.params.get("OsmE2eRepo") or DEFAULT_REPO).strip()
    if not REPO_RE.match(repo):
      raise _Fail("bad_repo", repo)
    base = f"https://github.com/{repo}/releases/latest/download"
    self._status("checking")
    try:
      r = requests.get(f"{base}/{META_FILE}", timeout=15)
    except requests.RequestException as e:
      raise _Fail("net_error", str(e)) from e
    if r.status_code == 404:
      raise _Fail("no_release")
    if r.status_code != 200:
      raise _Fail("http_error", str(r.status_code))
    try:
      meta = r.json()
    except ValueError as e:
      raise _Fail("bad_meta", "json") from e
    rd = meta.get("roads") if isinstance(meta, dict) else None
    osm_time = meta.get("osm_time") if isinstance(meta, dict) else None
    if not isinstance(rd, dict) or not isinstance(osm_time, int):
      raise _Fail("bad_meta", "roads")
    size, sha, fname = rd.get("size"), rd.get("sha256"), rd.get("file")
    if rd.get("format") != 1 or fname != ROADS_GZ or not isinstance(size, int) or not 0 < size <= MAX_GZ_BYTES \
       or not isinstance(sha, str) or not re.fullmatch(r"[0-9a-f]{64}", sha):
      raise _Fail("bad_meta", f"format {rd.get('format')}")

    local = local_info()
    if local and int(local.get("osm_time") or 0) >= osm_time and local.get("sha256") == sha:
      return "up_to_date"

    d = data_dir()
    d.mkdir(parents=True, exist_ok=True)
    raw_hint = rd.get("raw_size") if isinstance(rd.get("raw_size"), int) else size * 2.2
    if shutil.disk_usage(d).free < size + raw_hint * 1.2 + 50 * 1024 * 1024:
      raise _Fail("no_space")

    tmp_gz = d / (ROADS_GZ + ".download")
    tmp_raw = d / (ROADS_FILE + ".download")
    try:
      self._status("downloading", "", 0)
      h = hashlib.sha256()
      got = 0
      last_p = -1
      try:
        with requests.get(f"{base}/{ROADS_GZ}", timeout=30, stream=True) as resp:
          if resp.status_code != 200:
            raise _Fail("http_error", str(resp.status_code))
          with open(tmp_gz, "wb") as f:
            for chunk in resp.iter_content(chunk_size=256 * 1024):
              if not chunk:
                continue
              got += len(chunk)
              if got > size:
                raise _Fail("size_mismatch", f"{got} > {size}")
              h.update(chunk)
              f.write(chunk)
              p = int(got * 90 / size)
              if p != last_p:
                last_p = p
                self._status("downloading", "", p)
      except requests.RequestException as e:
        raise _Fail("net_error", str(e)) from e
      if got != size:
        raise _Fail("size_mismatch", f"{got} / {size}")
      if h.hexdigest() != sha:
        raise _Fail("sha_mismatch")

      # 解壓（串流，不整個讀進記憶體）
      self._status("downloading", "", 92)
      n = 0
      with gzip.open(tmp_gz, "rb") as src, open(tmp_raw, "wb") as dst:
        while True:
          b = src.read(1024 * 1024)
          if not b:
            break
          n += len(b)
          if n > MAX_RAW_BYTES:
            raise _Fail("bad_format", "too big")
          dst.write(b)
        dst.flush()
        os.fsync(dst.fileno())

      # 驗證格式（用 osm_e2ed 同一個讀取器開一次）
      self._status("downloading", "", 97)
      from openpilot.sunnypilot.osm_e2e.roads import RoadsDB
      try:
        db = RoadsDB(str(tmp_raw))
        ways, centers, osm_t, built_t = db.n_ways, db.n_centers, db.osm_time, db.generated_time
        del db
      except (ValueError, OSError) as e:
        raise _Fail("bad_format", str(e)) from e
      if ways < 1000:
        raise _Fail("bad_format", f"ways {ways}")

      os.replace(tmp_raw, d / ROADS_FILE)
      info = {
        "osm_time": int(osm_t or osm_time), "built_time": int(built_t or meta.get("built_time") or 0), "sha256": sha,
        "size": size, "raw_size": n, "ways": ways, "centers": centers,
        "signals": int(rd.get("signals") or 0), "downloaded": int(time.time()), "repo": repo,
      }
      tmp_info = d / (INFO_FILE + ".download")
      tmp_info.write_text(json.dumps(info))
      os.replace(tmp_info, d / INFO_FILE)
      return "updated"
    finally:
      for p in (tmp_gz, tmp_raw):
        try:
          p.unlink()
        except FileNotFoundError:
          pass
