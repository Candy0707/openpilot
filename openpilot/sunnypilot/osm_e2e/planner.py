"""
plannerd 用：osm_e2ed 發的 osmE2E 訊息 → 'blended' / None（2026-12-15）

和 opview 手機的 opviewIntersection（system/opview/common.py exp_command_mode_from_sm）分開讀，
longitudinal_planner.py 再合併成「任一方要 E2E 就 E2E」。
"""
from __future__ import annotations

import time
from typing import Any

SERVICE = "osmE2E"
TTL_DEFAULT_S = 1.0
TTL_MAX_S = 3.0


def osm_e2e_mode_from_sm(sm: Any, now: float | None = None) -> str | None:
  """有效時間（ttlMs，從 osm_e2ed 發出訊息的 logMonoTime 起算）內的 'blended'；沒收過、過期、none → None。
  SubMaster 沒訂這個服務也不丟例外。"""
  try:
    mono = sm.logMonoTime.get(SERVICE, 0)
  except AttributeError:
    return None
  if not mono:
    return None
  msg = sm[SERVICE]
  if str(msg.mode) != 'blended':
    return None
  now = time.monotonic() if now is None else now
  ttl = msg.ttlMs / 1000. if msg.ttlMs > 0 else TTL_DEFAULT_S
  age = now - mono * 1e-9
  if age < -1.0 or age > min(ttl, TTL_MAX_S):
    return None
  return 'blended'


def merge_modes(phone: str | None, osm: str | None) -> str | None:
  """任一方要 E2E（blended）就 E2E；否則照手機的指令（'acc' / None）"""
  if 'blended' in (phone, osm):
    return 'blended'
  return phone
