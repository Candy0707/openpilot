"""
動態E2E（OSM 號誌判定）comma 端單元測試（2026-12-15）

用程式產生的小地圖（格式同 opview-osm 的 tw_roads.bin），不需要網路與真實資料：
  pytest openpilot/sunnypilot/osm_e2e/tests/test_osm_e2e.py
"""
import math
import struct
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.osm_e2e.decider import Decider, LayerResolver, Target, TargetTracker, enter_m, limit_kph
from openpilot.sunnypilot.osm_e2e.planner import merge_modes, osm_e2e_mode_from_sm
from openpilot.sunnypilot.osm_e2e.roads import (CELL_M, HEADER, KIND_SIGNAL, KX, KY, LAT0, LON0, MAGIC, W_BRIDGE, RoadsDB)

LAT_B, LON_B = 24.15, 120.65          # 台中附近
M_LAT = 1 / 110540.
M_LON = 1 / (111320. * math.cos(math.radians(LAT_B)))


def _cell(lat, lon):
  return int((lat - LAT0) * KY // CELL_M) * 8192 + int((lon - LON0) * KX // CELL_M)


def build_map(path, ways):
  """ways：[(點列表 [(北 m, 東 m, flag)], 等級, flags, layer, 名稱)]（北 / 東相對 LAT_B / LON_B）"""
  strings, sidx = [], {}

  def sid(s):
    if not s:
      return 0xFFFFFFFF
    if s not in sidx:
      sidx[s] = len(strings)
      strings.append(s.encode())
    return sidx[s]

  wb, pb, grid, first = b'', b'', [], 0
  for pts, cls, flags, layer, name in ways:
    wb += struct.pack('<IHBBbBxxII', first, len(pts), cls, flags, layer, 0, sid(name), 0xFFFFFFFF)
    ll = [(LAT_B + n * M_LAT, LON_B + e * M_LON, f) for n, e, f in pts]
    for lat, lon, f in ll:
      pb += struct.pack('<iiB', round(lat * 1e7), round(lon * 1e7), f)
    for k in range(len(ll) - 1):
      cells = set()
      for a in range(11):
        cells.add(_cell(ll[k][0] + (ll[k + 1][0] - ll[k][0]) * a / 10, ll[k][1] + (ll[k + 1][1] - ll[k][1]) * a / 10))
      grid += [(c, first + k) for c in cells]
    first += len(pts)
  grid.sort()
  offs, acc = [], 0
  for b in strings:
    offs.append(acc)
    acc += len(b)
  offs.append(acc)
  sb = struct.pack(f'<{len(offs)}I', *offs) + b''.join(strings)
  gb = b''.join(struct.pack('<II', c, s) for c, s in grid)
  hdr = HEADER.pack(MAGIC, 1, 0, len(ways), first, len(strings), acc, len(grid), 0, 0, 1797259946, 1797196859)
  with open(path, 'wb') as f:
    f.write(hdr + wb + pb + sb + gb)


def pos(n, e):
  return LAT_B + n * M_LAT, LON_B + e * M_LON


@pytest.fixture
def db(tmp_path):
  p = tmp_path / 'tw_roads.bin'
  build_map(p, [
    # 0：平面南北向道路（residential），北方 300 m 處有路口號誌
    ([(0, 0, 0), (100, 0, 0), (200, 0, 0), (300, 0, 1), (400, 0, 0)], 6, 0, 0, '平面路'),
    # 1：正上方的高架（motorway、橋），北方 500 m 才有號誌（假設的匝道口）
    ([(0, 5, 0), (200, 5, 0), (400, 5, 0), (500, 5, 1)], 0, W_BRIDGE, 1, '高架'),
    # 2：東西向道路，在 1 km 外（不相干）
    ([(1000, 0, 0), (1000, 300, 1)], 3, 0, 0, '遠方路'),
  ])
  return RoadsDB(str(p))


def test_load(db):
  assert db.n_ways == 3 and db.osm_time == 1797196859
  assert db.name(0) == '平面路' and db.level(0) == 0 and db.level(1) == 1


def test_match_and_ahead(db):
  lat, lon = pos(50, 1)
  m = db.match(lat, lon, 0., 10.)
  assert m is not None
  # 平面和高架在同一個位置、方向一樣、高度層不同 → 沒有可信的上一次 → 分不出層
  assert m.ambiguous and m.stacked == 1 and len(m.alts) == 1
  res = {c.way: db.ahead(c) for c in [m, *m.alts]}
  assert res[0] is not None and res[0].kind == KIND_SIGNAL and res[0].d == pytest.approx(250., abs=2.)
  assert res[1] is None   # 高架的號誌在 450 m，超過往前找的 300 m


def test_continuity_breaks_tie(db):
  lat, lon = pos(50, 1)
  m0 = db.match(lat, lon, 0., 10.)
  # 假裝上一次可信地比對在平面路上 → 選平面路
  from openpilot.sunnypilot.osm_e2e.roads import RoadMatch
  prev = RoadMatch(way=0, seg=0, t=0.2, dir=1, d=1., score=0., heading=0., margin=None, n=1, ambiguous=False, stacked=0)
  m = db.match(lat, lon, 0., 10., prev=prev, prev_trusted=True)
  assert m0.ambiguous and not m.ambiguous and m.way == 0


def test_layer_resolver(db):
  lat, lon = pos(150, 2)
  m = db.match(lat, lon, 0., 15.)
  assert m.ambiguous
  lr = LayerResolver()
  ground = db.match(*pos(150, 0), 0., 15., prev=None)
  # 參考：在平面層（level 0），高度 30 m
  from openpilot.sunnypilot.osm_e2e.roads import RoadMatch
  lr.note_confirmed(db, RoadMatch(way=0, seg=1, t=.5, dir=1, d=0., score=0., heading=0., margin=None, n=1, ambiguous=False, stacked=0),
                    30., 2., 0., 0.)
  assert ground is not None
  # 高度沒變 → 同一層（平面）
  r = lr.resolve(db, m, 30.8, 2., 100., 5.)
  assert r is not None and r[1] == 'same' and db.level(([m] + m.alts)[r[0]].way) == 0
  # 爬升 8 m → 高架
  r = lr.resolve(db, m, 38., 2., 300., 20.)
  assert r is not None and r[1] == 'up' and db.level(([m] + m.alts)[r[0]].way) == 1
  # 3 m：介於中間 → 分不出來
  assert lr.resolve(db, m, 33., 2., 300., 20.) is None
  # 高度標準差太大 → 不判斷
  assert lr.resolve(db, m, 38., 20., 300., 20.) is None
  # 參考太舊（> 3 km）→ 不判斷
  assert lr.resolve(db, m, 38., 2., 4000., 20.) is None


def test_enter_distance():
  assert enter_m(30 / 3.6, 1) == pytest.approx(40.)
  assert enter_m(90 / 3.6, 1) == pytest.approx(160.)
  assert enter_m(65 / 3.6, 0) == pytest.approx(90.)
  assert enter_m(200 / 3.6, 2) == pytest.approx(170.)


def run(dec, d0, v, secs, dt=0.1, stacked=False, lim=80.):
  d, out = d0, []
  for _ in range(int(secs / dt)):
    dec.update(dt, d, v, stacked=stacked, limit_kph=lim)
    out.append((d, dec.command))
    d -= v * dt
  return out


def test_decider_enter_and_pass():
  dec = Decider(1)
  v = 50 / 3.6                    # 中：40 m + (160−40)×0.2 = 64 m
  out = run(dec, 200., v, 20.)
  first = next(d for d, c in out if c == 'blended')
  assert 55. < first <= 64.       # 進入距離內、連續 0.5 秒（約 7 m）後才切
  last = [d for d, c in out if c == 'blended'][-1]
  assert -10. - v * 0.6 < last < -10. + 1.  # 通過 10 m 後（再 0.5 秒）解除


def test_decider_speed_and_stacked():
  assert all(c is None for _, c in run(Decider(1), 100., 85 / 3.6, 3.))           # > 80 km/h
  assert any(c == 'blended' for _, c in run(Decider(1), 100., 85 / 3.6, 3., lim=90.))   # 省道號誌 90
  assert all(c is None for _, c in run(Decider(1), 100., 75 / 3.6, 3., stacked=True))  # 分不出層 ≥ 70 不切
  assert any(c == 'blended' for _, c in run(Decider(1), 60., 60 / 3.6, 3., stacked=True))


def test_tracker_hold():
  tr = TargetTracker()
  tr.set(Target('c1', 20., None, 1, '', 'road', 0., False), 0.)
  tr.set(Target('c2', 120., None, 1, '', 'road', 5., False), 5.)   # 換目標時舊的還在 15 m 前 → 保留
  assert tr.active(5.).id == 'c1'
  assert tr.active(40.).id == 'c2'                                # 通過舊目標 12 m 後放掉
  assert limit_kph(Target('x', 0, None, 1, '', 'road', 0, True)) == 90. and limit_kph(None) == 80.


def test_planner_mode():
  def sm(mode, ttl, mono_s):
    return _SM(mode, ttl, mono_s)
  assert osm_e2e_mode_from_sm(sm('blended', 1000, 10.), now=10.5) == 'blended'
  assert osm_e2e_mode_from_sm(sm('blended', 1000, 10.), now=11.5) is None
  assert osm_e2e_mode_from_sm(sm('none', 1000, 10.), now=10.1) is None
  assert merge_modes(None, 'blended') == 'blended' and merge_modes('blended', None) == 'blended'
  assert merge_modes('acc', None) == 'acc' and merge_modes(None, None) is None


class _SM:
  def __init__(self, mode, ttl, mono_s):
    self.logMonoTime = {'osmE2E': int(mono_s * 1e9)}
    self._m = SimpleNamespace(mode=mode, ttlMs=ttl)

  def __getitem__(self, k):
    return self._m
