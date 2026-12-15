"""
動態E2E（OSM 號誌判定）—— comma 端決策（2026-12-15）

Decider：和 opview 手機端 ExpDecider（lib/services/osm/osm_roads.dart）、roads_ref.Decider 相同的規則與常數：
  ・進入距離：車速 40 → 90 km/h 直線插值，兩端夾住；三段（短 30→150 m、中 40→160 m、長 50→170 m）
  ・距離 ≤ 進入距離 → E2E；進入後維持到通過路口 / 號誌 10 m
  ・進入 / 解除都要連續 0.5 秒
  ・車速 ≥ 上限不要求（一般 80 km/h；省道（OSM trunk / primary）上的號誌 / 行人穿越號誌 / 平交道 90 km/h）
  ・上下重疊分不出層 / 相鄰平行道路：照最近的候選號誌切，但 ≥ 70 km/h 不切
    （手機版這裡要相機確認；comma 端不做號誌偵測 → 使用者決定：70 km/h 以下照最近路口切、以上不切）

TargetTracker：同 osm_exp_service.dart 的 _setTarget / _dNow / hold（換目標時舊目標在 25 m 內保留到通過）。
LayerResolver：comma 端新增——用 GPS＋EKF 的相對高度判斷上下重疊道路在哪一層（手機版沒有，手機 GPS 高度不可靠）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from openpilot.sunnypilot.osm_e2e.roads import KIND_JUNCTION, PROVINCIAL_CLASSES, RoadMatch, RoadsDB

ENTER_KPH = (40., 90.)
PROFILES = {0: (30., 150.), 1: (40., 160.), 2: (50., 170.)}   # 0 短、1 中（預設）、2 長
PROFILE_NAMES = {0: 'short', 1: 'mid', 2: 'long'}
PASS_M = 10.
MAX_KPH = 80.
MAX_KPH_HIGH = 90.
STACKED_OSM_KPH = 70.
CONFIRM_S = 0.5
HOLD_WITHIN_M = 25.


def enter_m(v: float, profile: int = 1) -> float:
  return float(np.interp(max(v, 0.) * 3.6, ENTER_KPH, PROFILES.get(profile, PROFILES[1])))


class Decider:
  def __init__(self, profile: int = 1):
    self.profile = profile
    self.active = False
    self._pending, self._pending_t = False, 0.
    self.speed_ok = True
    self._sp_pending, self._sp_t = True, 0.
    self.why = ''

  def reset(self) -> None:
    self.active = self._pending = False
    self._pending_t = self._sp_t = 0.
    self.speed_ok = self._sp_pending = True
    self.why = ''

  def update(self, dt: float, d: float | None, v: float, stacked: bool = False, limit_kph: float = MAX_KPH) -> None:
    """d：到號誌 / 路口的距離（推算到現在；通過後為負；沒有 = None）；v：m/s"""
    enter = enter_m(v, self.profile)
    osm = d is not None and d >= -PASS_M and (self.active or d <= enter)
    cand = (osm and v * 3.6 < STACKED_OSM_KPH) if stacked else osm
    if cand == self._pending:
      self._pending_t += dt
    else:
      self._pending, self._pending_t = cand, 0.
    if self._pending != self.active and self._pending_t >= CONFIRM_S - 1e-6:
      self.active = self._pending
    c = v * 3.6 < limit_kph
    if c == self._sp_pending:
      self._sp_t += dt
    else:
      self._sp_pending, self._sp_t = c, 0.
    if self._sp_pending != self.speed_ok and self._sp_t >= CONFIRM_S - 1e-6:
      self.speed_ok = self._sp_pending
    if d is None:
      self.why = 'no_target'
    elif not self.speed_ok:
      self.why = 'speed'
    elif stacked and osm and v * 3.6 >= STACKED_OSM_KPH:
      self.why = 'stacked_fast'
    elif self.active:
      self.why = 'enter'
    elif d < -PASS_M:
      self.why = 'passed'
    else:
      self.why = 'far'

  @property
  def command(self) -> str | None:
    return 'blended' if self.active and self.speed_ok else None


@dataclass
class Target:
  id: str             # 同一個路口：有路口中心用 'c<中心>'，否則 'p<點>'
  d: float            # 比對當下的距離
  center_d: float | None
  kind: int
  road: str
  src: str            # road / stacked / adjacent
  odo: float          # 比對當下的里程
  provincial: bool    # 比對到的道路是 trunk / primary（省道上限 90 km/h 用）

  def d_now(self, odo: float) -> float:
    return self.d - (odo - self.odo)


class TargetTracker:
  def __init__(self):
    self.cur: Target | None = None
    self.hold: Target | None = None

  def reset(self) -> None:
    self.cur = self.hold = None

  def set(self, t: Target | None, odo: float) -> None:
    cur = self.cur
    if cur is not None and (t is None or t.id != cur.id) and cur.d_now(odo) < HOLD_WITHIN_M:
      # 換目標了，但舊目標就在眼前（通過中）：保留到通過
      if self.hold is None or self.hold.id != cur.id:
        self.hold = cur
    if t is not None and self.hold is not None and t.id == self.hold.id:
      self.hold = None   # 同一個路口：延續
    self.cur = t

  def active(self, odo: float) -> Target | None:
    if self.hold is not None and self.hold.d_now(odo) < -PASS_M - 2:
      self.hold = None
    return self.hold or self.cur


def limit_kph(t: Target | None) -> float:
  """同 osm_exp_service.dart _limitKph，comma 端沒有 TDX 道路等級 → 只看 OSM 道路等級"""
  if t is None or t.kind == KIND_JUNCTION:
    return MAX_KPH
  return MAX_KPH_HIGH if t.provincial else MAX_KPH


def is_provincial(db: RoadsDB, way: int) -> bool:
  return db.way_class(way) in PROVINCIAL_CLASSES


class LayerResolver:
  """上下重疊道路（高架 / 平面 / 地下道）選層：用 GPS＋EKF（gps_ins_fuser）的高度，和最後一次「確定在哪一層」時的高度比。

  做法：每次比對不模糊（只有一層、或靠連續性選出來）就記下（高度、那條路的高度層、里程）當參考；
  之後遇到分不出層的重疊路段，看現在高度 − 參考高度：
    ≥ +CLIMB_M → 選比參考層高的候選；≤ −CLIMB_M → 選比參考層低的；|差| ≤ SAME_M → 選同一層；
    只剩一條路符合才算選到。參考超過 REF_MAX_M 公尺或 REF_MAX_S 秒、或 EKF 高度標準差 > MAX_VSTD_M → 不判斷。
  門檻：國道 / 快速道路高架離地面約 6～15 m，一般陸橋 5～7 m；EKF 高度在幾公里內的相對變化（相機里程計＋坡度）比 GPS 絕對高度穩。
  """
  CLIMB_M = 4.0
  SAME_M = 2.5
  REF_MAX_M = 3000.
  REF_MAX_S = 300.
  MAX_VSTD_M = 6.0

  def __init__(self):
    self.ref: tuple[float, int, float, float] | None = None   # (高度, 高度層, 里程, 時間)
    self.last_dz: float = math.nan

  def reset(self) -> None:
    self.ref = None
    self.last_dz = math.nan

  def note_confirmed(self, db: RoadsDB, m: RoadMatch, alt: float, vstd: float, odo: float, t: float) -> None:
    if math.isfinite(alt) and vstd <= self.MAX_VSTD_M:
      self.ref = (alt, db.level(m.way), odo, t)

  def rel_alt(self, alt: float, odo: float, t: float) -> float:
    r = self.ref
    if r is None or not math.isfinite(alt) or odo - r[2] > self.REF_MAX_M or t - r[3] > self.REF_MAX_S:
      return math.nan
    return alt - r[0]

  def resolve(self, db: RoadsDB, m: RoadMatch, alt: float, vstd: float, odo: float, t: float) -> tuple[int, str] | None:
    """回傳（選到的候選索引：0 = m 本身、k = m.alts[k−1]，'up' / 'same' / 'down'）或 None（分不出來）"""
    dz = self.rel_alt(alt, odo, t)
    self.last_dz = dz
    if not math.isfinite(dz) or vstd > self.MAX_VSTD_M or self.ref is None:
      return None
    ref_level = self.ref[1]
    levels = [db.level(m.way)] + [db.level(a.way) for a in m.alts]
    if dz >= self.CLIMB_M:
      pick, ok = 'up', [i for i, lv in enumerate(levels) if lv > ref_level]
    elif dz <= -self.CLIMB_M:
      pick, ok = 'down', [i for i, lv in enumerate(levels) if lv < ref_level]
    elif abs(dz) <= self.SAME_M:
      pick, ok = 'same', [i for i, lv in enumerate(levels) if lv == ref_level]
    else:
      return None
    if len(ok) != 1:
      return None
    return ok[0], pick
