#!/usr/bin/env python3
# MIT License
#
# Copyright (c) 2026 Candy
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""掃描本倉庫所有符合前綴（預設 master-dev-*）的分支，檢查驗證狀態後依序 squash 整合至 master-dev。"""

import argparse
import os
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

# 確保可直接匯入同目錄下的 check_ci_status 與 squash_and_merge 常數
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
  sys.path.insert(0, str(SCRIPT_DIR))

from check_ci_status import DEFAULT_REQUIRED_CHECKS, evaluate_check_runs, fetch_check_runs
from squash_and_merge import EXIT_CONFLICT, EXIT_NO_DIFF, EXIT_SUCCESS


@dataclass(frozen=True)
class BranchCandidate:
  """待整合的遠端分支資訊。"""
  name: str
  sha: str
  subject: str


@dataclass(frozen=True)
class BranchResult:
  """單一分支的整合結果紀錄（供 Step Summary 輸出）。"""
  branch: str
  sha: str
  status: str  # merged | skipped_checks | skipped_no_diff | skipped_conflict | error
  detail: str


def run_cmd(cmd: list[str], check: bool = True) -> subprocess.CompletedProcess:
  """執行外部指令並回傳結果。"""
  return subprocess.run(cmd, capture_output=True, text=True, check=check)


def discover_branches(prefix: str, remote: str = "origin") -> list[BranchCandidate]:
  """列舉遠端所有名稱以 prefix 開頭的分支，並依分支名稱排序確保整合順序穩定。"""
  ref_pattern = f"refs/remotes/{remote}/{prefix}*"
  res = run_cmd(
    [
      "git",
      "for-each-ref",
      "--sort=refname",
      "--format=%(refname:short)\t%(objectname)\t%(contents:subject)",
      ref_pattern,
    ]
  )
  candidates: list[BranchCandidate] = []
  remote_prefix = f"{remote}/"
  for line in res.stdout.splitlines():
    if not line.strip():
      continue
    parts = line.split("\t", 2)
    full_ref = parts[0].strip()
    sha = parts[1].strip() if len(parts) > 1 else ""
    subject = parts[2].strip() if len(parts) > 2 else ""
    if not full_ref.startswith(remote_prefix):
      continue
    branch_name = full_ref[len(remote_prefix):]
    if branch_name.startswith(prefix):
      candidates.append(BranchCandidate(name=branch_name, sha=sha, subject=subject))
  return candidates


def format_commit_title(candidate: BranchCandidate) -> str:
  """產生統一且不會觸發 PR 洗版引用的 squash commit 標題。"""
  short_sha = candidate.sha[:7]
  subject = candidate.subject.strip() or candidate.name
  return f"{subject} ({candidate.name}@{short_sha})"


def format_summary_markdown(
  source_branch: str,
  target_branch: str,
  branch_prefix: str,
  results: list[BranchResult],
) -> str:
  """產生 GitHub Actions Step Summary 的 Markdown 報表。"""
  lines = [
    f"## CandyPilot `{target_branch}` 自動打包報告",
    "",
    f"- 基底分支：`{source_branch}`",
    f"- 掃描前綴：`{branch_prefix}*`",
    f"- 掃描總數：{len(results)}",
    "",
  ]
  if not results:
    lines.append(f"目前未發現符合 `{branch_prefix}*` 的分支，`{target_branch}` 已重設為 `{source_branch}`。")
    return "\n".join(lines) + "\n"

  lines.extend([
    "| 分支名稱 | Commit | 狀態 | 說明 |",
    "|---|---|---|---|",
  ])
  status_icons = {
    "merged": "✅ 已整合",
    "skipped_checks": "⏭️ 跳過（未通過驗證）",
    "skipped_no_diff": "⏭️ 跳過（無差異／已進入基底）",
    "skipped_conflict": "⚠️ 跳過（合併衝突）",
    "error": "❌ 錯誤",
  }
  for r in results:
    icon = status_icons.get(r.status, r.status)
    lines.append(f"| `{r.branch}` | `{r.sha[:7]}` | {icon} | {r.detail} |")

  return "\n".join(lines) + "\n"


def process_branches(
  repo: str,
  source_branch: str,
  target_branch: str,
  branch_prefix: str,
  squash_script_path: str,
  token: str,
  required_checks: tuple[str, ...] = DEFAULT_REQUIRED_CHECKS,
  fetcher=fetch_check_runs,
  discoverer=discover_branches,
  runner=run_cmd,
) -> list[BranchResult]:
  """重設 target_branch 至 origin/source_branch，並將所有通過驗證的分支依序 squash 疊加。"""
  # 先將目標分支重設回最新基底分支
  runner(["git", "checkout", "-B", target_branch, f"origin/{source_branch}"], check=True)

  candidates = discoverer(branch_prefix, "origin")
  results: list[BranchResult] = []

  for cand in candidates:
    print(f"--- Processing branch: {cand.name} ({cand.sha[:7]}) ---")
    try:
      runs = fetcher(repo, cand.sha, token)
      evaluation = evaluate_check_runs(runs, required_checks)
    except Exception as exc:
      print(f"Error querying checks for {cand.name}: {exc}")
      results.append(BranchResult(cand.name, cand.sha, "error", f"查詢 CI 狀態失敗：{exc}"))
      continue

    if not evaluation.passed:
      print(f"Skipping {cand.name}: {evaluation.reason}")
      results.append(BranchResult(cand.name, cand.sha, "skipped_checks", evaluation.reason))
      continue

    commit_title = format_commit_title(cand)
    merge_proc = runner(
      [
        sys.executable,
        squash_script_path,
        "--base",
        f"origin/{source_branch}",
        "--target",
        target_branch,
        "--title",
        commit_title,
        f"origin/{cand.name}",
      ],
      check=False,
    )

    if merge_proc.returncode == EXIT_SUCCESS:
      print(f"Merged {cand.name} into {target_branch}")
      results.append(BranchResult(cand.name, cand.sha, "merged", f"Squashed as `{commit_title}`"))
    elif merge_proc.returncode == EXIT_NO_DIFF:
      print(f"Skipped {cand.name}: no diff")
      results.append(BranchResult(cand.name, cand.sha, "skipped_no_diff", "與目標分支無差異（可能已合併至 master）"))
    elif merge_proc.returncode == EXIT_CONFLICT:
      print(f"Conflict while merging {cand.name}, skipping.")
      results.append(BranchResult(cand.name, cand.sha, "skipped_conflict", "合併發生衝突，已自動跳過並還原工作區"))
    else:
      err_msg = (merge_proc.stderr or merge_proc.stdout or "").strip().splitlines()
      short_err = err_msg[-1] if err_msg else f"exit code {merge_proc.returncode}"
      print(f"Unexpected error merging {cand.name}: {short_err}")
      runner(["git", "reset", "--hard", "HEAD"], check=False)
      results.append(BranchResult(cand.name, cand.sha, "error", f"未預期錯誤：{short_err}"))

  return results


def main() -> int:
  parser = argparse.ArgumentParser(description="Scan and squash validated feature branches into master-dev.")
  parser.add_argument("--repo", required=True, help="Repository full name (owner/repo).")
  parser.add_argument("--source-branch", default="master", help="Base branch to reset from.")
  parser.add_argument("--target-branch", default="master-dev", help="Target branch to assemble.")
  parser.add_argument("--branch-prefix", default="master-dev-", help="Prefix of branches to scan.")
  parser.add_argument("--squash-script-path", required=True, help="Path to squash_and_merge.py.")
  parser.add_argument("--summary-file", default="", help="Optional path to append Markdown summary.")
  args = parser.parse_args()

  token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN", "")
  if not token:
    print("Error: GITHUB_TOKEN or GH_TOKEN environment variable is required.", file=sys.stderr)
    return 1

  if not os.path.isfile(args.squash_script_path):
    print(f"Error: squash script not found at {args.squash_script_path}", file=sys.stderr)
    return 1

  results = process_branches(
    repo=args.repo,
    source_branch=args.source_branch,
    target_branch=args.target_branch,
    branch_prefix=args.branch_prefix,
    squash_script_path=args.squash_script_path,
    token=token,
  )

  summary_md = format_summary_markdown(
    args.source_branch,
    args.target_branch,
    args.branch_prefix,
    results,
  )
  print(summary_md)

  if args.summary_file:
    with open(args.summary_file, "a", encoding="utf-8") as fh:
      fh.write(summary_md)

  return 0


if __name__ == "__main__":
  sys.exit(main())
