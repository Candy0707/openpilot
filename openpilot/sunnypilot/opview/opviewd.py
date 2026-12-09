#!/usr/bin/env python3
"""
opviewd：給 opview（Android 手機 App）用的 comma 本機 HTTP 服務（port 5088）。

dragonpilot 系（dp0111pre）由 dashy serverd（:5088）提供車型讀寫；sunnypilot 沒有 dashy，
這裡只實作 opview 主畫面用到的三個端點，回應格式與 dp serverd 相同（opview comma_models_api.dart 不需分支判斷）：

  GET  /api/init            → {"branch": "sp", "opview": true, "isOffroad": bool}
                              （刻意不帶 dp_dev_dashy：opview 以 branch == "sp" 判斷為 sunnypilot，
                               裝置設定開 sunnylink 而不是 :5088 網頁）
  GET  /api/models          → {"model_list": {品牌: [車型名稱, …]}, "selected_model": "<車型名稱>" | "",
                               "apply_hint": "<設定後何時生效>"}
  POST /api/models/select   body {"selected_model": "<車型名稱>" | "[AUTO]" | ""}
  GET  /api/experimental_mode → {"experimental_mode": bool, "available": bool, "confirmed": bool, "reason": "<不能開的原因>" | ""}
  POST /api/experimental_mode   body {"enabled": bool} → 200 {"experimental_mode": bool}
                              | 400 / 403（不能開）/ 409（尚未確認實驗模式說明）{"error": "<原因>"}
                              （opview 側欄第一顆按鈕；與 dp serverd 相同介面）
  GET  /api/auto_hold       → {"paused": bool, "available": bool, "holding": bool}
  POST /api/auto_hold         body {"paused": bool} → 200 {"paused", "available", "holding"} | 400 / 409 {"error": "<原因>"}
                              （opview 直向道路畫面下方的 Auto Hold 按鈕：暫停 / 恢復；與 dp serverd 相同介面）

車型寫入 sunnypilot 的 CarPlatformBundle（與 設定 → 車輛 → 車型選擇 相同：{**car_list[name], "name": name}），
card.py 在每次 onroad 開始時讀取 → 不需重新開機，下次發動生效。

只在 opview 開啟時（opview_enabled：OpviewEnabled）由 manager 啟動（offroad 也執行）。
"""
import argparse
import json
import logging
import os
import socket
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from collections.abc import Callable
from typing import Any
from urllib.parse import urlparse

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.system.opview.common import (
  auto_hold_status, experimental_long_available, experimental_mode_status, handle_auto_hold,
  handle_experimental_mode, parse_exp_command,
)

OPVIEWD_PORT = 5088
AUTO_MODEL = "[AUTO]"
CAR_LIST_JSON = os.path.join(BASEDIR, "openpilot", "sunnypilot", "selfdrive", "car", "car_list.json")

HINT_OFFROAD = "下次發動（onroad）時生效，不需重新開機"
HINT_ONROAD = "行駛中變更：熄火後再次發動時生效"

logger = logging.getLogger("opviewd")


class CarList:
  """car_list.json（車型名稱 → {platform, make, model, year…}）；讀不到檔案時退回 CarList 參數。"""
  def __init__(self, params: Params, path: str = CAR_LIST_JSON):
    self.params = params
    self.path = path
    self._lock = threading.Lock()
    self._platforms: dict[str, dict] | None = None

  def platforms(self) -> dict[str, dict]:
    with self._lock:
      if self._platforms is None:
        data: Any = None
        try:
          with open(self.path) as f:
            data = json.load(f)
        except (OSError, ValueError):
          logger.exception("failed to read %s, falling back to CarList param", self.path)
          data = self.params.get("CarList")
        self._platforms = data if isinstance(data, dict) else {}
      return self._platforms

  def by_make(self) -> dict[str, list[str]]:
    out: dict[str, list[str]] = {}
    for name, data in self.platforms().items():
      make = (data or {}).get("make") or "Other"
      out.setdefault(str(make), []).append(name)
    return {make: sorted(names) for make, names in sorted(out.items())}


def selected_model(params: Params) -> str:
  bundle = params.get("CarPlatformBundle")
  if isinstance(bundle, dict):
    return str(bundle.get("name") or bundle.get("platform") or "")
  return ""


def is_offroad(params: Params) -> bool:
  return params.get_bool("IsOffroad")


def handle_init(params: Params) -> tuple[int, dict]:
  return 200, {"branch": "sp", "opview": True, "isOffroad": is_offroad(params)}


def handle_models(params: Params, cars: CarList) -> tuple[int, dict]:
  return 200, {
    "model_list": cars.by_make(),
    "selected_model": selected_model(params),
    "apply_hint": HINT_OFFROAD if is_offroad(params) else HINT_ONROAD,
  }


def handle_select(params: Params, cars: CarList, payload: Any) -> tuple[int, dict]:
  if not isinstance(payload, dict):
    return 400, {"error": "bad request"}
  name = str(payload.get("selected_model") or "")
  if name in ("", AUTO_MODEL):
    params.remove("CarPlatformBundle")
    logger.warning("opviewd: CarPlatformBundle cleared (auto fingerprint)")
  else:
    data = cars.platforms().get(name)
    if data is None:
      return 400, {"error": "unknown_model", "message": f"unknown model {name!r}"}
    params.put("CarPlatformBundle", {**data, "name": name})
    logger.warning("opviewd: CarPlatformBundle set to %s (%s)", name, data.get("platform"))
  return 200, {"status": "success", "apply_hint": HINT_OFFROAD if is_offroad(params) else HINT_ONROAD}


# --- 實驗模式開關 ---
# 條件比照 openpilot 設定頁（selfdrive/ui/layouts/settings/toggles.py）：
#   - 需要 openpilot 縱向控制（ui_state.has_longitudinal_control 同邏輯：
#     alphaLongitudinalAvailable → AlphaLongitudinalEnabled，否則 CarParams.openpilotLongitudinalControl）
#   - 需要 ExperimentalModeConfirmed（設定頁的實驗模式說明確認；這裡不代替使用者確認）
#   - 關閉一律允許
# selfdrived 的 params_thread 每 0.1 秒重讀 ExperimentalMode，寫入後即生效（與原廠設定頁 / onroad 按鈕相同）。
# --- opview：實驗模式、Auto Hold ---
# 判斷與回應格式在共用模組 openpilot/system/opview/common.py（dplcc、dp0111pre、Candy0707 test 同一份），
# 這裡只接 HTTP（ThreadingHTTPServer）。
class ExpCommandPublisher:
  """動態E2E模式-OSM判定（2026-12-09）：把 opview 手機的指令發成 cereal 訊息 opviewIntersection，plannerd 用 SubMaster 收。
  原本寫 /dev/shm/opview_exp_cmd.json、規劃器每 0.1 秒讀檔；改用訊息後不碰檔案，也會記進 rlog。
  ThreadingHTTPServer 每個請求一條執行緒 → PubMaster 用鎖保護；第一次收到指令才建立。"""
  def __init__(self):
    self._lock = threading.Lock()
    self._pm = None

  def __call__(self, rec: dict) -> None:
    import openpilot.cereal.messaging as messaging
    nan = float("nan")
    msg = messaging.new_message('opviewIntersection')
    msg.valid = True
    o = msg.opviewIntersection
    o.seq = max(0, min(int(rec.get("seq") or 0), 0xFFFFFFFF))
    o.mode = rec.get("mode") or "none"
    o.ttlMs = int(round(float(rec["ttl_s"]) * 1000))
    o.distance = rec["sig_m"] if rec.get("sig_m") is not None else nan
    o.centerDistance = rec["center_m"] if rec.get("center_m") is not None else nan
    o.kind = rec.get("kind") or ""
    o.road = rec.get("road") or ""
    o.src = rec.get("src") or ""
    o.reason = rec.get("reason") or ""
    with self._lock:
      if self._pm is None:
        self._pm = messaging.PubMaster(['opviewIntersection'])
      self._pm.send('opviewIntersection', msg)


def handle_exp_command_msg(payload: Any, publish: Callable[[dict], None]) -> tuple[int, dict]:
  """POST /api/opview/exp_command：驗證（共用 parse_exp_command）後發訊息。"""
  status, rec = parse_exp_command(payload)
  if status != 200:
    return status, rec
  publish(rec)
  return 200, {"ok": True}


def handle_experimental_status(params: Params, long_available: bool | None) -> tuple[int, dict]:
  return 200, experimental_mode_status(params, long_available)


def handle_auto_hold_status(params: Params) -> tuple[int, dict]:
  return 200, auto_hold_status(params)


class OpviewdHandler(BaseHTTPRequestHandler):
  protocol_version = "HTTP/1.1"
  server: "OpviewdHTTPServer"

  def _send(self, status: int, obj: dict) -> None:
    body = json.dumps(obj).encode()
    self.send_response(status)
    self.send_header("Content-Type", "application/json; charset=utf-8")
    self.send_header("Content-Length", str(len(body)))
    self.end_headers()
    if self.command != "HEAD":
      self.wfile.write(body)

  def _read_json(self) -> Any:
    length = int(self.headers.get("Content-Length", 0))
    raw = self.rfile.read(length) if length else b""
    return json.loads(raw) if raw else None

  def _dispatch(self) -> None:
    path = urlparse(self.path).path.rstrip("/")
    params, cars = self.server.params, self.server.cars
    try:
      if self.command in ("GET", "HEAD") and path == "/api/init":
        result = handle_init(params)
      elif self.command in ("GET", "HEAD") and path == "/api/models":
        result = handle_models(params, cars)
      elif self.command == "POST" and path == "/api/models/select":
        try:
          payload = self._read_json()
        except ValueError:
          result = (400, {"error": "bad request"})
        else:
          result = handle_select(params, cars, payload)
      elif self.command in ("GET", "HEAD") and path == "/api/experimental_mode":
        result = handle_experimental_status(params, self.server.long_available(params))
      elif self.command == "POST" and path == "/api/experimental_mode":
        try:
          payload = self._read_json()
        except ValueError:
          payload = None
        result = handle_experimental_mode(params, payload, self.server.long_available(params))
        if result[0] == 200:
          logger.warning("opviewd: ExperimentalMode=%s", result[1]["experimental_mode"])
      elif self.command in ("GET", "HEAD") and path == "/api/auto_hold":
        result = handle_auto_hold_status(params)
      elif self.command == "POST" and path == "/api/auto_hold":
        try:
          payload = self._read_json()
        except ValueError:
          payload = None
        result = handle_auto_hold(params, payload)
      elif self.command == "POST" and path == "/api/opview/exp_command":
        # 動態E2E模式-OSM判定：手機判斷路口 / 號誌前送 E2E 指令；2026-12-09 起發 cereal 訊息 opviewIntersection，
        # plannerd（sunnypilot longitudinal_planner）用 SubMaster 收、照做
        try:
          payload = self._read_json()
        except ValueError:
          payload = None
        result = handle_exp_command_msg(payload, self.server.publish_exp)
      elif path in ("/api/init", "/api/models", "/api/models/select", "/api/experimental_mode", "/api/auto_hold",
                    "/api/opview/exp_command"):
        result = (405, {"error": "method not allowed"})
      else:
        result = (404, {"error": "not found"})
    except Exception as e:
      logger.exception("opviewd: error handling %s %s", self.command, self.path)
      result = (500, {"error": "exception", "message": f"{type(e).__name__}: {e}"})
    self._send(*result)

  def do_GET(self) -> None:
    self._dispatch()

  def do_HEAD(self) -> None:
    self._dispatch()

  def do_POST(self) -> None:
    self._dispatch()

  def log_message(self, format: str, *args: object) -> None:  # noqa: A002  # stdlib override
    pass


class OpviewdHTTPServer(ThreadingHTTPServer):
  daemon_threads = True
  allow_reuse_address = True

  def server_bind(self) -> None:
    # IPv6 socket 同時收 IPv4（::ffff:a.b.c.d）：手機熱點時 opview 可能用 comma 的 IPv6 位址連 :5088
    if self.address_family == socket.AF_INET6 and hasattr(socket, "IPV6_V6ONLY"):
      try:
        self.socket.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
      except OSError:
        pass
    super().server_bind()
  params: Params
  cars: CarList
  long_available: Callable[[Params], bool | None]
  publish_exp: Callable[[dict], None]


def make_server(host: str, port: int, params: Params | None = None, cars: CarList | None = None) -> OpviewdHTTPServer:
  if ":" in host:  # IPv6 位址（"::" = IPv4 + IPv6 雙協定）
    server_cls = type("OpviewdHTTPServer6", (OpviewdHTTPServer,), {"address_family": socket.AF_INET6})
    server = server_cls((host, port), OpviewdHandler)
  else:
    server = OpviewdHTTPServer((host, port), OpviewdHandler)
  server.params = params or Params()
  server.cars = cars or CarList(server.params)
  server.long_available = experimental_long_available
  server.publish_exp = ExpCommandPublisher()
  return server


def main():
  parser = argparse.ArgumentParser(description="opview helper daemon")
  parser.add_argument("--host", type=str, default="::", help="Host to listen on（預設 :: = IPv4 + IPv6）")
  parser.add_argument("--port", type=int, default=OPVIEWD_PORT, help="Port to listen on")
  args = parser.parse_args()

  logging.basicConfig(level=logging.INFO)
  try:
    server = make_server(args.host, args.port)
  except OSError as e:
    if ":" not in args.host:
      raise
    logger.warning("opviewd: IPv6 不可用（%s），改只聽 IPv4", e)
    args.host = "0.0.0.0"
    server = make_server(args.host, args.port)
  logger.info("opviewd listening on %s:%d", args.host, args.port)
  server.serve_forever()


if __name__ == "__main__":
  main()
