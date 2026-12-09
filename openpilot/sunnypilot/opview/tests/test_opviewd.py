import json
import os
import socket
import threading
import urllib.request

import pytest

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.opview.opviewd import CarList, make_server, HINT_OFFROAD, HINT_ONROAD

CARS = {
  "Toyota Corolla 2020": {"platform": "TOYOTA_COROLLA_TSS2", "make": "Toyota", "model": "Corolla", "year": ["2020"]},
  "Toyota RAV4 2022": {"platform": "TOYOTA_RAV4_TSS2_2022", "make": "Toyota", "model": "RAV4", "year": ["2022"]},
  "Hyundai Custin 2023": {"platform": "HYUNDAI_CUSTIN_1ST_GEN", "make": "Hyundai", "model": "Custin", "year": ["2023"]},
}


class FakeParams:
  def __init__(self):
    self.store = {"IsOffroad": True}

  def get(self, key):
    return self.store.get(key)

  def get_bool(self, key):
    return bool(self.store.get(key))

  def put(self, key, value):
    self.store[key] = value

  def put_bool(self, key, value):
    self.store[key] = bool(value)

  def remove(self, key):
    self.store.pop(key, None)


class TestOpviewd(OpenpilotTestCase):
  def setup_method(self):
    self.params = FakeParams()
    cars = CarList(self.params, path="/nonexistent/car_list.json")
    self.params.put("CarList", CARS)  # 檔案讀不到時退回 CarList 參數
    self.server = make_server("127.0.0.1", 0, self.params, cars)
    self.port = self.server.server_address[1]
    self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
    self.thread.start()

  def teardown_method(self):
    self.server.shutdown()
    self.server.server_close()

  def _req(self, path, body=None):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(f"http://127.0.0.1:{self.port}{path}", data=data,
                                 headers={"Content-Type": "application/json"} if data else {})
    try:
      with urllib.request.urlopen(req, timeout=5) as r:
        return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
      return e.code, json.loads(e.read())

  def test_init(self):
    status, j = self._req("/api/init")
    assert status == 200 and j["branch"] == "sp" and j["isOffroad"] is True and "dp_dev_dashy" not in j

  def test_models_and_select(self):
    status, j = self._req("/api/models")
    assert status == 200
    assert j["model_list"] == {"Hyundai": ["Hyundai Custin 2023"], "Toyota": ["Toyota Corolla 2020", "Toyota RAV4 2022"]}
    assert j["selected_model"] == "" and j["apply_hint"] == HINT_OFFROAD

    status, _ = self._req("/api/models/select", {"selected_model": "Toyota Corolla 2020"})
    assert status == 200
    assert self.params.get("CarPlatformBundle") == {**CARS["Toyota Corolla 2020"], "name": "Toyota Corolla 2020"}
    assert self._req("/api/models")[1]["selected_model"] == "Toyota Corolla 2020"

    self.params.put("IsOffroad", False)
    status, j = self._req("/api/models/select", {"selected_model": "[AUTO]"})
    assert status == 200 and j["apply_hint"] == HINT_ONROAD
    assert self.params.get("CarPlatformBundle") is None

  def test_unknown_model(self):
    status, j = self._req("/api/models/select", {"selected_model": "Nope"})
    assert status == 400 and j["error"] == "unknown_model"
    assert self.params.get("CarPlatformBundle") is None

  def test_not_found(self):
    assert self._req("/api/settings")[0] == 404

  def test_exp_command(self):
    # 動態E2E模式-OSM判定（2026-12-09）：驗證後發 cereal 訊息 opviewIntersection（這裡換成記錄發了什麼）
    sent = []
    real = self.server.publish_exp
    self.server.publish_exp = sent.append
    try:
      status, j = self._req("/api/opview/exp_command", {"seq": 1, "mode": "blended", "ttl_ms": 1500, "sig_m": 80})
      assert status == 200 and j == {"ok": True}
      assert len(sent) == 1 and sent[0]["mode"] == "blended" and sent[0]["ttl_s"] == 1.5 and sent[0]["sig_m"] == 80.0
      assert self._req("/api/opview/exp_command", {"mode": "e2e"})[0] == 400
      assert len(sent) == 1  # 格式錯誤不發
      assert self._req("/api/opview/exp_command")[0] == 405
    finally:
      self.server.publish_exp = real

  def test_exp_command_message(self):
    # 真的發一次 cereal 訊息，用 SubMaster 收回來，再用規劃器的同一個函式判斷
    import openpilot.cereal.messaging as messaging
    from openpilot.sunnypilot.opview.opviewd import ExpCommandPublisher
    from openpilot.system.opview.common import exp_command_mode_from_sm, parse_exp_command
    sm = messaging.SubMaster(['opviewIntersection'])
    pub = ExpCommandPublisher()
    rec = parse_exp_command({"seq": 2, "mode": "blended", "ttl_ms": 1500, "sig_m": 42.5, "kind": "signal", "road": "中山路"})[1]
    for _ in range(50):
      pub(rec)
      sm.update(20)
      if sm.updated['opviewIntersection']:
        break
    assert sm.updated['opviewIntersection']
    o = sm['opviewIntersection']
    assert str(o.mode) == "blended" and o.ttlMs == 1500 and abs(o.distance - 42.5) < 1e-3 and o.road == "中山路"
    assert exp_command_mode_from_sm(sm) == "blended"

  def test_experimental_mode_requires_long_and_confirmation(self):
    self.server.long_available = lambda p: None  # 從未發動
    status, j = self._req("/api/experimental_mode", {"enabled": True})
    assert status == 403 and "發動" in j["error"]
    self.server.long_available = lambda p: False
    status, j = self._req("/api/experimental_mode", {"enabled": True})
    assert status == 403 and "縱向" in j["error"]
    status, j = self._req("/api/experimental_mode")
    assert status == 200 and j["available"] is False and "縱向" in j["reason"]
    self.server.long_available = lambda p: True
    status, j = self._req("/api/experimental_mode", {"enabled": True})
    assert status == 409 and "確認" in j["error"]
    assert self.params.get("ExperimentalMode") is None
    assert self.params.get("ExperimentalModeConfirmed") is None  # 不代替使用者確認

  def test_experimental_mode_toggle(self):
    self.server.long_available = lambda p: True
    self.params.put("ExperimentalModeConfirmed", True)
    assert self._req("/api/experimental_mode", {"enabled": True}) == (200, {"experimental_mode": True})
    assert self._req("/api/experimental_mode") == (200, {"experimental_mode": True, "available": True, "confirmed": True,
                                                    "reason": ""})
    # 關閉一律允許
    self.server.long_available = lambda p: False
    assert self._req("/api/experimental_mode", {"enabled": False}) == (200, {"experimental_mode": False})

  def test_experimental_mode_bad_body(self):
    self.server.long_available = lambda p: True
    status, _ = self._req("/api/experimental_mode", {"enabled": "on"})
    assert status == 400

  # --- opview Auto Hold 按鈕 ---
  def test_auto_hold_status(self):
    self.params.put("OpviewAutoHoldState", 1 | 4)
    assert self._req("/api/auto_hold") == (200, {"paused": False, "available": True, "holding": True})

  def test_auto_hold_bad_body(self):
    self.params.put("OpviewAutoHoldState", 1)
    assert self._req("/api/auto_hold", {"paused": "yes"})[0] == 400
    assert "OpviewAutoHoldPaused" not in self.params.store

  def test_auto_hold_pause_requires_available(self):
    status, j = self._req("/api/auto_hold", {"paused": True})
    assert status == 409 and "未啟用" in j["error"]
    assert "OpviewAutoHoldPaused" not in self.params.store

  def test_auto_hold_pause_and_resume(self):
    self.params.put("OpviewAutoHoldState", 1)
    status, j = self._req("/api/auto_hold", {"paused": True})
    assert status == 200 and j["paused"] is True
    self.params.put("OpviewAutoHoldState", 0)  # 恢復一律允許（即使已熄火 / 不可用）
    status, j = self._req("/api/auto_hold", {"paused": False})
    assert status == 200 and j["paused"] is False


@pytest.mark.skipif(not socket.has_ipv6, reason="no IPv6")
def test_dual_stack_ipv4_and_ipv6():
  """預設 :: 要同時收 IPv4 與 IPv6（opview 可能用 comma 的 IPv6 位址連 :5088）。"""
  params = FakeParams()
  try:
    server = make_server("::", 0, params, CarList(params, path="/nonexistent/car_list.json"))
  except OSError:
    pytest.skip("IPv6 unavailable")
  server.long_available = lambda p: False
  port = server.server_address[1]
  t = threading.Thread(target=server.serve_forever, daemon=True)
  t.start()
  try:
    for host in ("127.0.0.1", "[::1]"):
      with urllib.request.urlopen(f"http://{host}:{port}/api/experimental_mode", timeout=5) as r:
        j = json.loads(r.read())
      assert j["available"] is False and "縱向" in j["reason"]
  finally:
    server.shutdown()
    server.server_close()
