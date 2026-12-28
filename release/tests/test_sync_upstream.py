#!/usr/bin/env python3
# MIT License - Copyright (c) 2026 Candy
"""release/ci/sync_upstream.py 單元測試。"""

import sys
import unittest
from pathlib import Path

CI_DIR = Path(__file__).resolve().parent.parent / "ci"
if str(CI_DIR) not in sys.path:
  sys.path.insert(0, str(CI_DIR))

from sync_upstream import (
  SyncState,
  build_conflict_pr_body,
  build_sync_commit_message,
  parse_sync_state,
  should_skip_sync,
)


class TestSyncUpstream(unittest.TestCase):
  def test_parse_sync_state_from_commit_message(self):
    msg = build_sync_commit_message(
      upstream_branch="master",
      upstream_sha="1111111111111111111111111111111111111111",
      overlay_branch="master",
      overlay_sha="2222222222222222222222222222222222222222",
    )
    state = parse_sync_state(msg)
    self.assertEqual(state.upstream_sha, "1111111111111111111111111111111111111111")
    self.assertEqual(state.overlay_sha, "2222222222222222222222222222222222222222")

  def test_parse_sync_state_from_conflict_pr_body(self):
    body = build_conflict_pr_body(
      target_branch="master-sunnypilot",
      upstream_branch="master",
      upstream_sha="aaaaaaa1111111",
      overlay_branch="master",
      overlay_sha="bbbbbbb2222222",
      conflicted_files=["openpilot/selfdrive/controls/controlsd.py"],
    )
    state = parse_sync_state(body)
    self.assertEqual(state.upstream_sha, "aaaaaaa1111111")
    self.assertEqual(state.overlay_sha, "bbbbbbb2222222")
    self.assertIn("controlsd.py", body)

  def test_should_skip_sync_logic(self):
    recorded = SyncState("aaa1111", "bbb2222")
    # 兩邊都沒更新 -> 跳過（保護已合併的手動解衝突結果）
    self.assertTrue(should_skip_sync(recorded, "aaa1111", "bbb2222", force=False))
    # 強制模式 -> 不跳過
    self.assertFalse(should_skip_sync(recorded, "aaa1111", "bbb2222", force=True))
    # 上游有新 commit -> 重新比對
    self.assertFalse(should_skip_sync(recorded, "ccc3333", "bbb2222", force=False))
    # 自家有新 commit -> 重新比對
    self.assertFalse(should_skip_sync(recorded, "aaa1111", "ddd4444", force=False))


if __name__ == "__main__":
  unittest.main()
