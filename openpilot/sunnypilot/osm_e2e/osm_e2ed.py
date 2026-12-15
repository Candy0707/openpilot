#!/usr/bin/env python3
"""
osm_e2ed：動態E2E（OSM 號誌判定）在 comma 端執行（2026-12-15）

原本整套判斷在 opview 手機（lib/services/osm/osm_exp_service.dart），comma 只照手機送來的指令做。
這支把「道路比對 → 沿路找號誌 → 依車速決定要不要 E2E」搬到 comma，定位改用 comma 自己的 GPS＋EKF 融合（gps_ins_fuser 的
gpsLocationIns），並用 EKF 的相對高度判斷高架 / 平面（手機版沒有）。**不做號誌偵測（相機）**。

輸入（SubMaster）：
  gpsLocationIns  gps_ins_fuser 的融合定位（20 Hz）。fused = True：融合位置（已補 GPS 延遲，是「現在」的位置）；
                  fused = False 但 gpsOK：退回原始 GPS（有延遲 gpsLatencySec，用車速補）
  carState        vEgo（里程推算）
輸出（PubMaster）：osmE2E（10 Hz）。plannerd 收：mode = blended 且在有效時間內 → 不混合、直接用模型 E2E 加速度；
  和 opview 手機的 opviewIntersection 是「任一方要 E2E 就 E2E」（longitudinal_planner.py）。

規則（和手機版相同，見 decider.py）：
  進入距離依車速 40～90 km/h 插值（設定 OsmE2eEnterProfile：短 / 中 / 長），通過路口 10 m 交回，進入 / 解除連續 0.5 秒；
  一般 80 km/h、省道（OSM trunk / primary）上的號誌 / 行人穿越號誌 / 平交道 90 km/h 以上不介入；
  只有標了號誌的路口、行人穿越號誌、平交道才算（沒標號誌的路口不算：手機版要相機確認，comma 端沒有相機判斷）；
  上下重疊先用高度選層（LayerResolver），還是分不出來 / 有相鄰平行道路 → 照最近的候選號誌，70 km/h 以上不切。

參數：OsmE2eEnabled（開關）、OsmE2eEnterProfile（0 短 / 1 中 / 2 長）。資料：<mapd 根目錄>/e2e/tw_roads.bin（data.py 下載）。
"""
from __future__ import annotations

import math
import os
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.osm_e2e.data import roads_path
from openpilot.sunnypilot.osm_e2e.decider import (Decider, LayerResolver, Target, TargetTracker, enter_m,
                                                  is_provincial, limit_kph)
from openpilot.sunnypilot.osm_e2e.roads import KIND_NAMES, MOTORWAY_CLASSES, RoadMatch, RoadsDB

RATE_HZ = 10.
MATCH_EVERY = 2            # 每 2 個 tick（0.2 秒）比對一次
FUSED_MAX_STD_M = 15.      # 融合位置標準差 ≤ 這個才用（同手機版 EKF 斷訊推算上限）
FUSED_MAX_HD_STD = 15.     # 度
RAW_MAX_ACC_M = 25.        # 原始 GPS 精度門檻（同手機版 gpsMaxAcc）
HEADING_MIN_SPEED = 2.0    # m/s：原始 GPS 低於這個車速不用 GPS 航向
FIX_STALE_S = 3.0          # 沒有可用定位超過這個 → 不知道在哪
TARGET_KEEP_S = 8.0        # 超過這個 → 放掉目前目標
TRUST_KEEP_S = 6.0         # 可信比對保留多久（GPS 短暫中斷）
CMD_TTL_MS = 1000          # 指令有效時間（plannerd 端）
PARAM_EVERY_S = 1.0
DATA_CHECK_EVERY_S = 5.0


class OsmE2eService:
  def __init__(self, params: Params | None = None):
    self.params = params or Params()
    self.db: RoadsDB | None = None
    self._db_stamp: tuple[float, int] | None = None
    self._last_data_check = -1e9
    self.enabled = False
    self.profile = 1
    self._last_param = -1e9
    self.decider = Decider()
    self.tracker = TargetTracker()
    self.layers = LayerResolver()
    self.odo = 0.
    self.match: RoadMatch | None = None
    self.trusted: RoadMatch | None = None
    self.trusted_t = -1e9
    self.fix_t = -1e9
    self.known = False
    self.why_unknown = 'start'
    self.stacked = False
    self.adjacent = 0
    self.pos_src = 'none'
    self.heading: float | None = None
    self.alt = math.nan
    self.vstd = math.inf
    self.layer_pick = ''
    self._tick = 0

  # ---------------------------------------------------------------- 資料 / 參數
  def _refresh_params(self, now: float) -> None:
    if now - self._last_param < PARAM_EVERY_S:
      return
    self._last_param = now
    en = self.params.get_bool("OsmE2eEnabled")
    if en != self.enabled:
      self.enabled = en
      self._reset_state()
      cloudlog.info(f"osm_e2ed: {'開啟' if en else '關閉'}")
    try:
      p = int(self.params.get("OsmE2eEnterProfile") or 1)
    except (TypeError, ValueError):
      p = 1
    self.profile = p if p in (0, 1, 2) else 1
    self.decider.profile = self.profile

  def _refresh_data(self, now: float) -> None:
    if now - self._last_data_check < DATA_CHECK_EVERY_S:
      return
    self._last_data_check = now
    p = roads_path()
    try:
      st = os.stat(p)
      stamp = (st.st_mtime, st.st_size)
    except OSError:
      if self.db is not None:
        cloudlog.info("osm_e2ed: 道路資料已刪除")
      self.db, self._db_stamp = None, None
      return
    if stamp == self._db_stamp:
      return
    try:
      t0 = time.monotonic()
      self.db = RoadsDB(str(p))
      self._db_stamp = stamp
      self._reset_state()
      cloudlog.info(f"osm_e2ed: 載入道路資料 {self.db.n_ways} 條道路、OSM 時間 {self.db.osm_time}，{time.monotonic() - t0:.2f} 秒")
    except (OSError, ValueError) as e:
      self.db, self._db_stamp = None, stamp
      cloudlog.error(f"osm_e2ed: 道路資料讀取失敗 {e}")

  def _reset_state(self) -> None:
    self.decider.reset()
    self.tracker.reset()
    self.layers.reset()
    self.match = self.trusted = None
    self.trusted_t = -1e9
    self.known = False
    self.stacked = False
    self.adjacent = 0

  # ---------------------------------------------------------------- 定位
  def _position(self, gps, gps_valid: bool, v: float) -> tuple[float, float, float, float] | None:
    """回傳（lat、lon、航向、補償距離 m）或 None。補償距離：原始 GPS 有延遲，比對到的距離要再扣掉這段"""
    self.pos_src = 'none'
    if not gps_valid or not gps.hasFix:
      return None
    lat, lon = float(gps.latitude), float(gps.longitude)
    if not (math.isfinite(lat) and math.isfinite(lon)) or (lat == 0. and lon == 0.):
      return None
    hacc = float(gps.horizontalAccuracy)
    if gps.fused:
      if not (0. < hacc <= FUSED_MAX_STD_M) or not (float(gps.bearingAccuracyDeg) <= FUSED_MAX_HD_STD):
        return None
      self.pos_src = 'fused'
      self.heading = float(gps.bearingDeg) % 360.
      self.alt, self.vstd = float(gps.altitude), float(gps.verticalAccuracy)
      return lat, lon, self.heading, 0.
    # 退回原始 GPS（融合還沒收斂）
    if not gps.gpsOK or not (0. < hacc <= RAW_MAX_ACC_M):
      return None
    if v > HEADING_MIN_SPEED and math.isfinite(gps.bearingDeg):
      self.heading = float(gps.bearingDeg) % 360.
    if self.heading is None:
      return None
    self.pos_src = 'gps'
    self.alt, self.vstd = math.nan, math.inf
    lag = float(gps.gpsLatencySec) if math.isfinite(gps.gpsLatencySec) and 0. <= gps.gpsLatencySec <= 1.5 else 0.5
    return lat, lon, self.heading, v * lag

  # ---------------------------------------------------------------- 比對
  def _match_at(self, lat: float, lon: float, h: float, v: float, back_m: float, now: float) -> None:
    db = self.db
    assert db is not None
    trusted = self.trusted is not None and now - self.trusted_t < TRUST_KEEP_S
    m = db.match(lat, lon, h, v, prev=self.trusted if trusted else self.match, prev_trusted=trusted)
    self.stacked, self.adjacent, self.layer_pick = False, 0, ''
    if m is None:
      self.match = None
      self.known, self.why_unknown = False, 'no_road'
      self.tracker.set(None, self.odo)
      return
    odo_at = self.odo - back_m
    if m.ambiguous:
      # 高架 / 平面：用 EKF 相對高度選層
      r = self.layers.resolve(db, m, self.alt, self.vstd, self.odo, now)
      if r is not None:
        idx, pick = r
        if idx > 0:
          a = m.alts[idx - 1]
          lv = db.level(a.way)
          adj = [c for c in m.adjacent if db.level(c.way) == lv and not db.connected(a.way, c.way)]
          m = RoadMatch(way=a.way, seg=a.seg, t=a.t, dir=a.dir, d=a.d, score=m.score, heading=m.heading, margin=m.margin,
                        n=m.n, ambiguous=False, stacked=m.stacked, adjacent=adj)
        else:
          m.ambiguous = False
          m.alts = []
        m.layer_pick = pick
        self.layer_pick = pick
    else:
      self.layers.last_dz = self.layers.rel_alt(self.alt, self.odo, now)
    self.match = m
    self.adjacent = len(m.adjacent)
    self.known = True
    if m.ambiguous:
      self.stacked = True
    else:
      self.trusted, self.trusted_t = m, now
      self.layers.note_confirmed(db, m, self.alt, self.vstd, self.odo, now)
    layers = [m, *m.alts] if m.ambiguous else [m]
    sig = None
    for c in layers:
      a = db.ahead(c)
      if a is not None and (sig is None or a.d < sig.d):
        sig = a
    t = None
    if sig is not None:
      ci = db.center_of(sig.point)
      src = 'stacked' if m.ambiguous else ('adjacent' if self.adjacent else 'road')
      t = Target(f'c{ci}' if ci is not None else f'p{sig.point}', sig.d, sig.center_d, sig.kind, sig.road, src, odo_at,
                 is_provincial(db, m.way))
    self.tracker.set(t, self.odo)

  # ---------------------------------------------------------------- 每 tick
  def step(self, gps, gps_valid: bool, v: float, dt: float, now: float):
    self._refresh_params(now)
    self._refresh_data(now)
    v = max(float(v), 0.) if math.isfinite(v) else 0.
    self.odo += v * dt
    self._tick += 1
    if not self.enabled or self.db is None:
      self.decider.reset()
      return None
    pos = self._position(gps, gps_valid, v)
    if pos is not None:
      self.fix_t = now
      if self._tick % MATCH_EVERY == 0:
        self._match_at(*pos[:3], v, pos[3], now)
    else:
      age = now - self.fix_t
      if age > FIX_STALE_S:
        self.known, self.why_unknown = False, 'gps'
      if age > TARGET_KEEP_S:
        self.tracker.reset()
    t = self.tracker.active(self.odo)
    d = t.d_now(self.odo) if t is not None else None
    lim = limit_kph(t)
    self.decider.update(dt, d, v, stacked=(self.stacked or self.adjacent > 0) and self.known, limit_kph=lim)
    return t, d, lim

  def fill(self, msg, res, v: float) -> None:
    o = msg.osmE2E
    nan = float('nan')
    o.enabled = self.enabled
    o.dataOk = self.db is not None
    o.osmTime = int(self.db.osm_time) if self.db is not None else 0
    o.mode = self.decider.command or 'none'
    o.ttlMs = CMD_TTL_MS
    o.known = self.known
    o.posSrc = self.pos_src
    o.enterProfile = self.profile
    if res is None:
      o.distance = o.centerDistance = o.enterDistance = o.limitKph = o.relAlt = nan
      o.why = 'disabled' if not self.enabled else 'no_data'
      return
    t, d, lim = res
    o.distance = float(d) if d is not None else nan
    o.centerDistance = float(t.center_d - (self.odo - t.odo)) if (t is not None and t.center_d is not None) else nan
    o.kind = KIND_NAMES.get(t.kind, '') if t is not None else ''
    o.road = (t.road if t is not None else '')[:64]
    o.src = t.src if t is not None else ''
    o.stacked = self.stacked
    o.adjacent = min(self.adjacent, 255)
    o.layerPick = self.layer_pick
    o.relAlt = float(self.layers.last_dz) if math.isfinite(self.layers.last_dz) else nan
    o.enterDistance = enter_m(v, self.profile)
    o.limitKph = lim
    o.speedOk = self.decider.speed_ok
    o.why = self.decider.why if (self.known or d is not None) else self.why_unknown
    m = self.match
    o.wayIndex = m.way if m is not None else -1
    o.motorway = bool(m is not None and self.db is not None and self.db.way_class(m.way) in MOTORWAY_CLASSES)


def main():
  params = Params()
  sm = messaging.SubMaster(['gpsLocationIns', 'carState'], ignore_alive=['gpsLocationIns'], ignore_valid=['gpsLocationIns'])
  pm = messaging.PubMaster(['osmE2E'])
  svc = OsmE2eService(params)
  rk = Ratekeeper(RATE_HZ, print_delay_threshold=None)
  last_cmd = None
  while True:
    sm.update(0)
    now = time.monotonic()
    gps = sm['gpsLocationIns']
    gps_valid = sm.recv_frame['gpsLocationIns'] > 0 and (now - sm.logMonoTime['gpsLocationIns'] * 1e-9) < 1.0
    v = float(sm['carState'].vEgo) if sm.recv_frame['carState'] > 0 else 0.
    res = svc.step(gps, gps_valid, v, 1. / RATE_HZ, now)
    msg = messaging.new_message('osmE2E')
    msg.valid = True
    svc.fill(msg, res, v)
    pm.send('osmE2E', msg)
    cmd = svc.decider.command
    if cmd != last_cmd:
      d = res[1] if res else None
      cloudlog.info(f"osm_e2ed: 指令 {cmd or '不介入'}（{'-' if d is None else f'{d:.0f} m'}，{v * 3.6:.0f} km/h，{svc.decider.why}）")
      last_cmd = cmd
    rk.keep_time()


if __name__ == "__main__":
  main()
