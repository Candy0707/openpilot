"""
tw_roads.bin（opview-osm 產生的台灣道路＋號誌資料）讀取、道路比對、沿路往前找號誌 —— comma 端（2026-12-15）

演算法與常數和 opview 手機端相同（lib/services/osm/osm_roads.dart；Python 參考實作 tools/osm_signals/roads_ref.py），
差別只在資料結構：comma 端用 numpy memmap 直接對應「已解壓」的 tw_roads.bin（約 53 MB），
不把 220 萬個點轉成 Python list（roads_ref.py 那樣做會吃掉數百 MB 記憶體、載入要幾十秒）。

檔案格式（little-endian，見 opview tools/osm_signals/build_tw_roads.py）：
  header 44 B：'TWRD'、version u16、pad u16、ways、points、strings、string_bytes、grid、centers、links、產生時間、OSM 時間
  ways   20 B：first_point u32、n_points u16、class u8、flags u8（bit0 單行順向、bit1 單行逆向、bit2 橋、bit3 隧道）、
               layer i8、maxspeed u8、pad u16、name u32、ref u32
  points  9 B：lat×1e7 i32、lon×1e7 i32、flag u8（bit0-1：1 路口號誌 / 2 行人穿越號誌 / 3 無號誌路口；
               bit2 只管順向、bit3 只管逆向、bit4 鐵路平交道）
  strings：(n+1)×4 B offset 表＋UTF-8
  grid    8 B：cell u32、segment u32（100 m 格子；cell = cy×8192+cx），依 cell 排序
  centers 12 B：路口中心 lat/lon e7、合併節點數、flags、路臂數
  links   8 B：point → center，依 point 排序
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

import numpy as np

MAGIC = b'TWRD'
HEADER = struct.Struct('<4sHHIIIIIIIII')
WAY_DT = np.dtype([('first', '<u4'), ('n', '<u2'), ('cls', 'u1'), ('flags', 'u1'), ('layer', 'i1'), ('maxspeed', 'u1'),
                   ('pad', '<u2'), ('name', '<u4'), ('ref', '<u4')])
POINT_DT = np.dtype([('lat', '<i4'), ('lon', '<i4'), ('flag', 'u1')])
GRID_DT = np.dtype([('cell', '<u4'), ('seg', '<u4')])
CENTER_DT = np.dtype([('lat', '<i4'), ('lon', '<i4'), ('n', 'u1'), ('flags', 'u1'), ('arms', 'u1'), ('pad', 'u1')])
LINK_DT = np.dtype([('point', '<u4'), ('center', '<u4')])
assert WAY_DT.itemsize == 20 and POINT_DT.itemsize == 9 and GRID_DT.itemsize == 8 and CENTER_DT.itemsize == 12

NO_STR = 0xFFFFFFFF
CELL_M = 100.
KX = 111320. * math.cos(math.radians(23.5))
KY = 110540.
LON0, LAT0 = 119.0, 21.5
W_ONEWAY, W_ONEWAY_REV, W_BRIDGE, W_TUNNEL = 1, 2, 4, 8

# 道路等級（build_tw_roads.ROAD_CLASSES 的索引）
ROAD_CLASSES = ('motorway', 'trunk', 'primary', 'secondary', 'tertiary', 'unclassified', 'residential', 'living_street',
                'motorway_link', 'trunk_link', 'primary_link', 'secondary_link', 'tertiary_link')
FAST_CLASSES = frozenset({0, 1, 8, 9})          # motorway / trunk / 其 link
MOTORWAY_CLASSES = frozenset({0, 8})
PROVINCIAL_CLASSES = frozenset({1, 2, 9, 10})   # trunk / primary / 其 link（TDX 沒在跑時當成「省道」）

KIND_SIGNAL, KIND_CROSSING, KIND_JUNCTION, KIND_RAIL = 1, 2, 3, 4
KIND_NAMES = {KIND_SIGNAL: 'signal', KIND_CROSSING: 'crossing', KIND_JUNCTION: 'junction', KIND_RAIL: 'rail'}

MATCH_RADIUS_M = 35.
MATCH_HEADING_DEG = 50.
MAX_AHEAD_M = 300.
STACK_RADIUS_M = 30.
STACK_HEADING_DEG = 30.
FAST_SPEED = 22.2   # m/s（80 km/h）


def angdiff(a: float, b: float) -> float:
  return abs((a - b + 180.) % 360. - 180.)


def norm_name(s: str | None) -> str:
  return (s or '').replace(' ', '').replace('臺', '台')


@dataclass
class Cand:
  way: int
  seg: int
  t: float
  dir: int
  d: float


@dataclass
class RoadMatch:
  way: int
  seg: int
  t: float
  dir: int          # 1 = 順著點的順序走，-1 = 逆向
  d: float          # 到線段的距離（m）
  score: float
  heading: float    # 道路行進方向（度）
  margin: float | None
  n: int            # 候選道路數
  ambiguous: bool   # 上下重疊分不出哪一層
  stacked: int      # 上下重疊的其他道路數
  alts: list[Cand] = field(default_factory=list)       # ambiguous 時的其他層候選
  adjacent: list[Cand] = field(default_factory=list)   # 相鄰平行道路（同層、不相連）
  layer_pick: str = ''                                 # 高度判斷選層的結果（'up' / 'same' / 'down'；沒用 = ''）


@dataclass
class RoadAhead:
  d: float                 # 到號誌點（m）
  center_d: float | None   # 到路口中心（沒有對應中心 = None）
  kind: int
  road: str
  point: int
  way: int


class RoadsDB:
  def __init__(self, path: str):
    self.path = path
    buf = np.memmap(path, dtype=np.uint8, mode='r')
    if len(buf) < HEADER.size:
      raise ValueError('檔案太小')
    h = HEADER.unpack_from(bytes(buf[:HEADER.size]), 0)
    if h[0] != MAGIC or h[1] != 1:
      raise ValueError(f'格式不對（magic {h[0]!r}、version {h[1]}）')
    nw, npt, ns, nsb, ng, nc, nl = h[3:10]
    self.generated_time, self.osm_time = int(h[10]), int(h[11])
    o = HEADER.size
    need = o + nw * 20 + npt * 9 + (ns + 1) * 4 + nsb + ng * 8 + nc * 12 + nl * 8
    if len(buf) < need:
      raise ValueError(f'檔案不完整（{len(buf)} / {need} bytes）')

    def take(dt, n):
      nonlocal o
      a = np.frombuffer(buf, dtype=dt, count=n, offset=o)
      o += n * dt.itemsize
      return a

    self.ways = take(WAY_DT, nw)
    pts = take(POINT_DT, npt)
    self.str_offs = take(np.dtype('<u4'), ns + 1)
    self._str_base = o
    o += nsb
    grid = take(GRID_DT, ng)
    self.centers = take(CENTER_DT, nc)
    links = take(LINK_DT, nl)
    self._buf = buf

    # 常用欄位複製成連續陣列（約 60 MB）：結構陣列的欄位是跨步 view，searchsorted 每次都會整個複製一份（每次 ~1 ms）
    c = np.ascontiguousarray
    self.way_first = self.ways['first'].astype(np.int64)
    self.way_n = self.ways['n'].astype(np.int64)
    self.way_cls = c(self.ways['cls'])
    self.way_flags = c(self.ways['flags'])
    self.way_layer = c(self.ways['layer'])
    self.way_name = c(self.ways['name'])
    self.way_ref = c(self.ways['ref'])
    self.lat_e7 = c(pts['lat'])
    self.lon_e7 = c(pts['lon'])
    self.flag = c(pts['flag'])
    self.gcell = c(grid['cell'])
    self.gseg = c(grid['seg'])
    self.link_point = c(links['point'])
    self.link_center = c(links['center'])
    if nw and not np.all(np.diff(self.way_first) > 0):
      raise ValueError('道路點索引不是遞增')
    # 道路端點（接下一條路用）：key = lat_e7 << 32 | lon_e7（uint32），依 key 排序
    starts = self.way_first
    endsi = self.way_first + self.way_n - 1
    k_start = self._key(self.lat_e7[starts], self.lon_e7[starts])
    k_end = self._key(self.lat_e7[endsi], self.lon_e7[endsi])
    keys = np.concatenate([k_start, k_end])
    wids = np.concatenate([np.arange(nw, dtype=np.int64), np.arange(nw, dtype=np.int64)])
    at_start = np.concatenate([np.ones(nw, dtype=bool), np.zeros(nw, dtype=bool)])
    order = np.argsort(keys, kind='stable')
    self.end_keys, self.end_way, self.end_at_start = keys[order], wids[order], at_start[order]
    self.n_ways, self.n_points, self.n_centers = nw, npt, nc
    self._name_cache: dict[int, str] = {}

  # ------------------------------------------------------------------ 基本
  @staticmethod
  def _key(lat_e7, lon_e7):
    return (np.asarray(lat_e7, dtype=np.int64) << 32) | (np.asarray(lon_e7, dtype=np.int64) & 0xFFFFFFFF)

  def string(self, i: int) -> str:
    if i == NO_STR or i >= len(self.str_offs) - 1:
      return ''
    s = self._name_cache.get(i)
    if s is None:
      a, b = int(self.str_offs[i]), int(self.str_offs[i + 1])
      s = bytes(self._buf[self._str_base + a:self._str_base + b]).decode('utf-8', 'replace')
      self._name_cache[i] = s
    return s

  def name(self, wi: int) -> str:
    n = int(self.way_name[wi])
    return self.string(n) if n != NO_STR else self.string(int(self.way_ref[wi]))

  def ref(self, wi: int) -> str:
    return self.string(int(self.way_ref[wi]))

  def ident(self, wi: int) -> str:
    return self.name(wi) or f'_{int(self.way_cls[wi])}'

  def way_class(self, wi: int) -> int:
    return int(self.way_cls[wi])

  def way_of(self, i: int) -> int:
    return int(np.searchsorted(self.way_first, np.int64(i), side='right')) - 1

  def lat(self, i: int) -> float:
    return int(self.lat_e7[i]) / 1e7

  def lon(self, i: int) -> float:
    return int(self.lon_e7[i]) / 1e7

  def xy(self, i: int, kx: float) -> tuple[float, float]:
    return (self.lon(i) - LON0) * kx, (self.lat(i) - LAT0) * KY

  def seg_heading(self, s: int) -> float:
    kx = 111320. * math.cos(math.radians(self.lat(s)))
    x1, y1 = self.xy(s, kx)
    x2, y2 = self.xy(s + 1, kx)
    return math.degrees(math.atan2(x2 - x1, y2 - y1)) % 360.

  def seg_len(self, s: int) -> float:
    kx = 111320. * math.cos(math.radians(self.lat(s)))
    x1, y1 = self.xy(s, kx)
    x2, y2 = self.xy(s + 1, kx)
    return math.hypot(x2 - x1, y2 - y1)

  def level(self, wi: int) -> int:
    """高度層：layer 有標用 layer，否則 橋 1 / 隧道 −1 / 平面 0"""
    lay = int(self.way_layer[wi])
    if lay != 0:
      return lay
    f = int(self.way_flags[wi])
    return 1 if f & W_BRIDGE else -1 if f & W_TUNNEL else 0

  def is_tunnel(self, wi: int) -> bool:
    return bool(int(self.way_flags[wi]) & W_TUNNEL)

  def _ends_at(self, i: int) -> list[tuple[int, bool]]:
    k = np.int64(self._key(self.lat_e7[i], self.lon_e7[i]))
    lo = int(np.searchsorted(self.end_keys, k, side='left'))
    hi = int(np.searchsorted(self.end_keys, k, side='right'))
    return [(int(self.end_way[j]), bool(self.end_at_start[j])) for j in range(lo, hi)]

  def _end_keys_of(self, wi: int) -> tuple[int, int]:
    a = int(self.way_first[wi])
    b = a + int(self.way_n[wi]) - 1
    return int(self._key(self.lat_e7[a], self.lon_e7[a])), int(self._key(self.lat_e7[b], self.lon_e7[b]))

  def connected(self, wa: int, wb: int) -> bool:
    ea = set(self._end_keys_of(wa))
    eb = self._end_keys_of(wb)
    return eb[0] in ea or eb[1] in ea

  def _segs_near(self, lat: float, lon: float) -> set[int]:
    cx, cy = int((lon - LON0) * KX // CELL_M), int((lat - LAT0) * KY // CELL_M)
    out: set[int] = set()
    for dy in (-1, 0, 1):
      for dx in (-1, 0, 1):
        c = (cy + dy) * 8192 + cx + dx
        if c < 0:
          continue
        cu = np.uint32(c)   # 和陣列同型別，否則 numpy 會把整個 280 萬筆格子表轉型（每次 ~1 ms）
        lo = int(np.searchsorted(self.gcell, cu, side='left'))
        hi = int(np.searchsorted(self.gcell, cu, side='right'))
        if hi > lo:
          out.update(int(s) for s in self.gseg[lo:hi])
    return out

  def center_of(self, point: int) -> int | None:
    j = int(np.searchsorted(self.link_point, np.uint32(point), side='left'))
    if j < len(self.link_point) and int(self.link_point[j]) == point:
      return int(self.link_center[j])
    return None

  # ------------------------------------------------------------------ 比對
  def match(self, lat: float, lon: float, heading: float, speed: float, prev: RoadMatch | None = None,
            prev_trusted: bool = False, tdx_auth: str | None = None, tdx_road: str | None = None) -> RoadMatch | None:
    """同 roads_ref.Roads.match / osm_roads.dart match。prev_trusted：上一次比對可信（不是 ambiguous）"""
    kx = 111320. * math.cos(math.radians(lat))
    x, y = (lon - LON0) * kx, (lat - LAT0) * KY
    cands = []
    near = self._segs_near(lat, lon)
    if not near:
      return None
    # 幾何部分向量化（市區 9 格可能有上千個線段；逐一用 numpy 純量存取太慢）
    segs = np.fromiter(near, dtype=np.int64, count=len(near))
    segs.sort()
    wis = np.searchsorted(self.way_first, segs, side='right') - 1
    ok = segs + 1 < self.way_first[wis] + self.way_n[wis]
    segs, wis = segs[ok], wis[ok]
    x1 = (self.lon_e7[segs] / 1e7 - LON0) * kx
    y1 = (self.lat_e7[segs] / 1e7 - LAT0) * KY
    x2 = (self.lon_e7[segs + 1] / 1e7 - LON0) * kx
    y2 = (self.lat_e7[segs + 1] / 1e7 - LAT0) * KY
    vx, vy = x2 - x1, y2 - y1
    l2 = vx * vx + vy * vy
    with np.errstate(divide='ignore', invalid='ignore'):
      tt = np.where(l2 == 0, 0., np.clip(((x - x1) * vx + (y - y1) * vy) / np.where(l2 == 0, 1., l2), 0., 1.))
    dd = np.hypot(x - (x1 + vx * tt), y - (y1 + vy * tt))
    hs_all = np.degrees(np.arctan2(vx, vy)) % 360.
    wfl = self.way_flags[wis].astype(np.int64)
    dfwd = np.abs((heading - hs_all + 180.) % 360. - 180.)
    dbwd = np.abs((heading - (hs_all + 180.) + 180.) % 360. - 180.)
    dfwd = np.where(wfl & W_ONEWAY_REV, np.inf, dfwd)
    dbwd = np.where(wfl & W_ONEWAY, np.inf, dbwd)
    keep = np.nonzero((dd <= MATCH_RADIUS_M) & (np.minimum(dfwd, dbwd) <= MATCH_HEADING_DEG))[0]
    for j in keep:
      s, wi = int(segs[j]), int(wis[j])
      t, d, hs = float(tt[j]), float(dd[j]), float(hs_all[j])
      # 和 roads_ref 相同的取法：(差, 方向) 取小（相同時 −1 優先）
      opts = []
      if dfwd[j] != np.inf:
        opts.append((float(dfwd[j]), 1))
      if dbwd[j] != np.inf:
        opts.append((float(dbwd[j]), -1))
      diff, dr = min(opts)
      cls = int(self.way_cls[wi])
      sc = d / 10. + diff / 25.
      if speed > FAST_SPEED and cls not in FAST_CLASSES:
        sc += 1.5
      if prev is not None:
        if prev.way == wi and prev.dir == dr:
          sc -= 1.2
        elif self.connected(prev.way, wi):
          sc -= .5
      if tdx_auth == 'Freeway':
        sc += -1. if cls in FAST_CLASSES else 1.
      elif tdx_auth is not None and cls in MOTORWAY_CLASSES:
        sc += 1.
      if tdx_road and norm_name(tdx_road) in (norm_name(self.name(wi)), norm_name(self.ref(wi) or None)):
        sc -= .8
      cands.append((sc, wi, s, t, dr, d, hs if dr > 0 else (hs + 180.) % 360.))
    if not cands:
      return None
    cands.sort()
    best = cands[0]
    # 上下重疊：30 m 內、方向差 < 30°、高度層不同（每條路只取分數最好的線段）
    stacked, seen = [], {best[1]}
    for c in cands:
      if c[1] not in seen and c[5] <= STACK_RADIUS_M and angdiff(c[6], best[6]) < STACK_HEADING_DEG \
         and self.level(c[1]) != self.level(best[1]):
        seen.add(c[1])
        stacked.append(c)
    ambiguous = False
    if stacked and best[5] <= STACK_RADIUS_M:
      cont = [c for c in [best] + stacked if prev is not None and prev_trusted and
              (c[1] == prev.way or self.connected(prev.way, c[1]))]
      if cont:
        best = min(cont)
      else:
        ambiguous = True
    # 相鄰平行道路：30 m 內、方向差 < 30°、同高度層、和比對結果不相連
    adj, seen2 = [], {best[1]} | {c[1] for c in stacked}
    for c in cands:
      if c[1] not in seen2 and c[5] <= STACK_RADIUS_M and angdiff(c[6], best[6]) < STACK_HEADING_DEG \
         and self.level(c[1]) == self.level(best[1]) and not self.connected(best[1], c[1]):
        seen2.add(c[1])
        adj.append(Cand(c[1], c[2], c[3], c[4], c[5]))
    other = [c for c in cands if c[1] != best[1]]
    alts = [Cand(c[1], c[2], c[3], c[4], c[5]) for c in stacked] if ambiguous else []
    return RoadMatch(way=best[1], seg=best[2], t=best[3], dir=best[4], d=best[5], score=best[0], heading=best[6],
                     margin=(other[0][0] - best[0]) if other else None, n=len({c[1] for c in cands}),
                     ambiguous=ambiguous, stacked=len(stacked), alts=alts, adjacent=adj)

  # ------------------------------------------------------------------ 往前找
  def ahead(self, m: RoadMatch | Cand, junctions: bool = False, max_m: float = MAX_AHEAD_M) -> RoadAhead | None:
    """沿比對到的路往前找號誌（同 roads_ref.Roads.ahead）"""
    wi, s, t, dr = m.way, m.seg, m.t, m.dir
    first, last = int(self.way_first[wi]), int(self.way_first[wi] + self.way_n[wi]) - 1
    dist = (1. - t) * self.seg_len(s) if dr > 0 else t * self.seg_len(s)
    i = s + 1 if dr > 0 else s
    prev_h = self.seg_heading(s) if dr > 0 else (self.seg_heading(s) + 180.) % 360.
    hops = 0
    visited = {wi}
    while dist <= max_m:
      k = self._kind_at(i, dr, junctions)
      if k:
        return RoadAhead(dist, self._center_d(i, dist, prev_h), k, self.name(wi), i, wi)
      nxt = i + dr
      if first <= nxt <= last:
        dist += self.seg_len(min(i, nxt))
        prev_h = self.seg_heading(i) if dr > 0 else (self.seg_heading(nxt) + 180.) % 360.
        i = nxt
        continue
      hops += 1
      if hops > 4:
        return None
      nb = self._next_way(wi, i, prev_h, visited)
      if nb is None:
        return None
      wi, at_start = nb
      visited.add(wi)
      first, last = int(self.way_first[wi]), int(self.way_first[wi] + self.way_n[wi]) - 1
      dr = 1 if at_start else -1
      i = first if at_start else last
      nxt = i + dr
      dist += self.seg_len(min(i, nxt))
      prev_h = self.seg_heading(i) if dr > 0 else (self.seg_heading(nxt) + 180.) % 360.
      i = nxt
    return None

  def _center_d(self, i: int, dist: float, h: float) -> float | None:
    ci = self.center_of(i)
    if ci is None:
      return None
    c = self.centers[ci]
    kx = 111320. * math.cos(math.radians(self.lat(i)))
    x, y = self.xy(i, kx)
    cx, cy = (int(c['lon']) / 1e7 - LON0) * kx, (int(c['lat']) / 1e7 - LAT0) * KY
    hr = math.radians(h)
    return dist + (cx - x) * math.sin(hr) + (cy - y) * math.cos(hr)

  def _kind_at(self, i: int, dr: int, junctions: bool) -> int:
    f = int(self.flag[i])
    k = f & 3
    if k in (1, 2) and not ((f & 4 and dr < 0) or (f & 8 and dr > 0)):
      return k
    if f & 16:
      return KIND_RAIL
    if k == 3 and junctions:
      return k
    return 0

  def _next_way(self, wi: int, i: int, prev_h: float, visited: set[int]) -> tuple[int, bool] | None:
    me = self.ident(wi)
    best = None
    for wj, at_start in self._ends_at(i):
      if wj in visited:
        continue
      f = int(self.way_flags[wj])
      if (at_start and f & W_ONEWAY_REV) or (not at_start and f & W_ONEWAY):
        continue
      a = int(self.way_first[wj])
      h = self.seg_heading(a) if at_start else (self.seg_heading(a + int(self.way_n[wj]) - 2) + 180.) % 360.
      turn = angdiff(h, prev_h)
      same = self.ident(wj) == me and not me.startswith('_')
      if same and turn < 60.:
        key = (0, turn)
      elif turn < 45.:
        key = (1, turn)
      else:
        continue
      if best is None or key < best[0]:
        best = (key, wj, at_start)
    return None if best is None else (best[1], best[2])
