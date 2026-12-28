#!/usr/bin/env python3
# MIT License - Copyright (c) 2026 Candy
"""release/ci/squash_and_merge.py 與 squash_and_merge_branches.py 單元測試。"""

import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

CI_DIR = Path(__file__).resolve().parent.parent / "ci"
if str(CI_DIR) not in sys.path:
  sys.path.insert(0, str(CI_DIR))

import squash_and_merge
from squash_and_merge import EXIT_CONFLICT, EXIT_NO_DIFF, EXIT_SUCCESS, squash_merge_branches
from squash_and_merge_branches import (
  BranchCandidate,
  format_commit_title,
  format_summary_markdown,
  process_branches,
)


class TestSquashAndMergeBranches(unittest.TestCase):
  def test_format_commit_title(self):
    cand = BranchCandidate(name="master-dev-dtsc", sha="1234567890abcdef", subject="feat: tune dtsc")
    self.assertEqual(format_commit_title(cand), "feat: tune dtsc (master-dev-dtsc@1234567)")

  def test_process_branches_handles_all_outcomes(self):
    candidates = [
      BranchCandidate("master-dev-a", "aaaaaaa1111", "feat: A"),
      BranchCandidate("master-dev-b", "bbbbbbb2222", "feat: B"),
      BranchCandidate("master-dev-c", "ccccccc3333", "feat: C"),
      BranchCandidate("master-dev-d", "ddddddd4444", "feat: D"),
    ]

    def fake_fetch(_repo, sha, _token):
      if sha.startswith("bbbbbbb"):
        return [{"id": 1, "name": "unit tests", "status": "completed", "conclusion": "failure"}]
      return [
        {"id": 1, "name": "static analysis", "status": "completed", "conclusion": "success"},
        {"id": 2, "name": "build release", "status": "completed", "conclusion": "success"},
        {"id": 3, "name": "unit tests", "status": "completed", "conclusion": "success"},
      ]

    def fake_runner(cmd, check=True):
      if "origin/master-dev-a" in cmd:
        return subprocess.CompletedProcess(cmd, EXIT_SUCCESS, "ok", "")
      if "origin/master-dev-c" in cmd:
        return subprocess.CompletedProcess(cmd, EXIT_NO_DIFF, "no diff", "")
      if "origin/master-dev-d" in cmd:
        return subprocess.CompletedProcess(cmd, EXIT_CONFLICT, "conflict", "")
      return subprocess.CompletedProcess(cmd, 0, "", "")

    results = process_branches(
      repo="Candy0707/openpilot",
      source_branch="master",
      target_branch="master-dev",
      branch_prefix="master-dev-",
      squash_script_path="/tmp/squash_and_merge.py",
      token="tok",
      fetcher=fake_fetch,
      discoverer=lambda _p, _r: candidates,
      runner=fake_runner,
    )

    status_map = {r.branch: r.status for r in results}
    self.assertEqual(status_map["master-dev-a"], "merged")
    self.assertEqual(status_map["master-dev-b"], "skipped_checks")
    self.assertEqual(status_map["master-dev-c"], "skipped_no_diff")
    self.assertEqual(status_map["master-dev-d"], "skipped_conflict")

    summary = format_summary_markdown("master", "master-dev", "master-dev-", results)
    self.assertIn("master-dev-a", summary)
    self.assertIn("已整合", summary)
    self.assertIn("合併衝突", summary)

  def test_squash_merge_branches_mocked_exit_codes(self):
    # 模擬成功合併（diff --cached --quiet 回傳 1 代表有變更）
    def fake_git_success(cmd, check=True):
      if cmd[:2] == ["git", "branch"]:
        return subprocess.CompletedProcess(cmd, 0, "master\nmaster-dev\n", "")
      if cmd[:3] == ["git", "diff", "--cached"]:
        return subprocess.CompletedProcess(cmd, 1, "", "")
      return subprocess.CompletedProcess(cmd, 0, "", "")

    with patch.object(squash_and_merge, "run_git_command", side_effect=fake_git_success):
      self.assertEqual(squash_merge_branches("master", "master-dev", ["master-dev-a"], "feat a"), EXIT_SUCCESS)

    # 模擬無差異（diff --cached --quiet 回傳 0）
    def fake_git_nodiff(cmd, check=True):
      if cmd[:2] == ["git", "branch"]:
        return subprocess.CompletedProcess(cmd, 0, "master\nmaster-dev\n", "")
      return subprocess.CompletedProcess(cmd, 0, "", "")

    with patch.object(squash_and_merge, "run_git_command", side_effect=fake_git_nodiff):
      self.assertEqual(squash_merge_branches("master", "master-dev", ["master-dev-a"], "feat a"), EXIT_NO_DIFF)

    # 模擬衝突（merge --squash 回傳非 0）
    def fake_git_conflict(cmd, check=True):
      if cmd[:2] == ["git", "branch"]:
        return subprocess.CompletedProcess(cmd, 0, "master\nmaster-dev\n", "")
      if cmd[:3] == ["git", "merge", "--squash"]:
        return subprocess.CompletedProcess(cmd, 1, "CONFLICT", "")
      return subprocess.CompletedProcess(cmd, 0, "", "")

    with patch.object(squash_and_merge, "run_git_command", side_effect=fake_git_conflict):
      self.assertEqual(squash_merge_branches("master", "master-dev", ["master-dev-d"], "feat d"), EXIT_CONFLICT)

  @unittest.skipUnless(shutil.which("git"), "git binary not available in current environment")
  def test_real_git_squash_script_success_nodiff_and_conflict(self):
    squash_script = str(CI_DIR / "squash_and_merge.py")
    with tempfile.TemporaryDirectory() as tmp:
      repo = Path(tmp)
      git = lambda *args: subprocess.run(["git", *args], cwd=repo, check=True, capture_output=True, text=True)
      git("init", "-b", "master")
      git("config", "user.name", "Candy")
      git("config", "user.email", "candy@example.com")

      (repo / "base.txt").write_text("line1\n", encoding="utf-8")
      git("add", "base.txt")
      git("commit", "-m", "init")

      # 建立可乾淨合併的分支
      git("checkout", "-b", "master-dev-ok")
      (repo / "feature.txt").write_text("hello\n", encoding="utf-8")
      git("add", "feature.txt")
      git("commit", "-m", "add feature")

      # 建立會衝突的分支
      git("checkout", "master")
      git("checkout", "-b", "master-dev-conflict")
      (repo / "feature.txt").write_text("different\n", encoding="utf-8")
      git("add", "feature.txt")
      git("commit", "-m", "conflict feature")

      git("checkout", "master")
      r1 = subprocess.run(
        [sys.executable, squash_script, "--base", "master", "--target", "master-dev", "--title", "feat ok", "master-dev-ok"],
        cwd=repo, capture_output=True, text=True,
      )
      self.assertEqual(r1.returncode, EXIT_SUCCESS)

      r2 = subprocess.run(
        [sys.executable, squash_script, "--base", "master", "--target", "master-dev", "--title", "feat ok again", "master-dev-ok"],
        cwd=repo, capture_output=True, text=True,
      )
      self.assertEqual(r2.returncode, EXIT_NO_DIFF)

      r3 = subprocess.run(
        [sys.executable, squash_script, "--base", "master", "--target", "master-dev", "--title", "feat conflict", "master-dev-conflict"],
        cwd=repo, capture_output=True, text=True,
      )
      self.assertEqual(r3.returncode, EXIT_CONFLICT)
      status = git("status", "--porcelain").stdout.strip()
      self.assertEqual(status, "")


if __name__ == "__main__":
  unittest.main()
