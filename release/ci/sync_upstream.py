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

"""CandyPilot 上游整合腳本（模式 A：以上游為基底 + 3-way merge 疊加自家分支）。

核心機制：
1. 以 commit trailer（Upstream-SHA / Overlay-SHA）追蹤上次整合或手動解衝突的基準點。
   - 若上游與自家皆無新 commit，直接跳過，避免覆蓋剛合併的 Conflict PR。
2. 嘗試以 upstream/<upstream_branch> 為基底，執行 3-way merge 併入 origin/<overlay_branch>。
3. 合併成功時：
   - 以自家 workflows_source_branch（預設 master）覆蓋 .github/workflows/，
     並清除上游 sunnypilot-master-dev-prep.yaml 與 sunnypilot-build-prebuilt.yaml，避免重複觸發。
   - 推送至目標分支，並自動關閉過期的 Conflict PR（若存在）。
4. 合併衝突時：
   - 確保目標分支存在於遠端（首次建立時以 origin/<overlay_branch> 初始化）。
   - 建立 conflict/<target_branch> 分支並開啟／更新指向目標分支的 Conflict PR，
     在 PR 內標明衝突檔案清單與手動解決步驟；下次須待上游或自家有新 commit 才重新比對。
"""

import argparse
import json
import os
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

UPSTREAM_CONFLICT_LABEL = "upstream-conflict"
UPSTREAM_WORKFLOWS_TO_REMOVE: tuple[str, ...] = (
  ".github/workflows/sunnypilot-build-prebuilt.yaml",
  ".github/workflows/sunnypilot-master-dev-prep.yaml",
)

UPSTREAM_SHA_RE = re.compile(r"^Upstream-SHA:\s*([0-9a-fA-F]{7,40})\s*$", re.MULTILINE)
OVERLAY_SHA_RE = re.compile(r"^Overlay-SHA:\s*([0-9a-fA-F]{7,40})\s*$", re.MULTILINE)


@dataclass(frozen=True)
class SyncState:
  """從既有提交或 PR 解析出的上次同步基準 SHA。"""
  upstream_sha: str | None
  overlay_sha: str | None


def run_cmd(cmd: list[str], check: bool = True) -> subprocess.CompletedProcess:
  """執行外部指令。"""
  print(f"Running: {' '.join(cmd)}")
  return subprocess.run(cmd, capture_output=True, text=True, check=check)


def parse_sync_state(text: str) -> SyncState:
  """從 commit 訊息或 PR 內容解析 Upstream-SHA 與 Overlay-SHA。"""
  up_match = UPSTREAM_SHA_RE.search(text or "")
  ov_match = OVERLAY_SHA_RE.search(text or "")
  return SyncState(
    upstream_sha=up_match.group(1) if up_match else None,
    overlay_sha=ov_match.group(1) if ov_match else None,
  )


def should_skip_sync(
  recorded_state: SyncState,
  current_upstream_sha: str,
  current_overlay_sha: str,
  force: bool = False,
) -> bool:
  """判斷上游與自家分支是否皆無變動（無變動則跳過，保留既有整合或手動解衝突結果）。"""
  if force:
    return False
  return (
    recorded_state.upstream_sha == current_upstream_sha
    and recorded_state.overlay_sha == current_overlay_sha
  )


def get_remote_branch_exists(remote: str, branch: str, runner=run_cmd) -> bool:
  """檢查遠端分支是否存在。"""
  res = runner(["git", "ls-remote", "--heads", remote, branch], check=False)
  return res.returncode == 0 and f"refs/heads/{branch}" in res.stdout


def read_recorded_state_from_branch(ref: str, runner=run_cmd) -> SyncState:
  """檢查目標分支最近 10 筆 commit 訊息，尋找最近一次記錄的 Upstream-SHA 與 Overlay-SHA。"""
  res = runner(["git", "log", "-n", "10", "--format=%B%n---COMMIT-SEP---", ref], check=False)
  if res.returncode != 0:
    return SyncState(None, None)
  for block in res.stdout.split("---COMMIT-SEP---"):
    state = parse_sync_state(block)
    if state.upstream_sha and state.overlay_sha:
      return state
  return SyncState(None, None)


def find_open_conflict_pr(repo: str, target_branch: str, conflict_branch: str, runner=run_cmd) -> dict | None:
  """透過 gh CLI 查詢是否已有開啟中的 Conflict PR。"""
  res = runner(
    [
      "gh",
      "pr",
      "list",
      "--repo",
      repo,
      "--state",
      "open",
      "--base",
      target_branch,
      "--head",
      conflict_branch,
      "--json",
      "number,title,body,url",
    ],
    check=False,
  )
  if res.returncode != 0 or not res.stdout.strip():
    return None
  prs = json.loads(res.stdout)
  return prs[0] if prs else None


def ensure_label_exists(repo: str, label: str, runner=run_cmd) -> None:
  """確保倉庫存在指定標籤（若不存在則建立）。"""
  runner(
    [
      "gh",
      "label",
      "create",
      label,
      "--repo",
      repo,
      "--color",
      "D93F0B",
      "--description",
      "Upstream sync conflict requiring manual resolution",
      "--force",
    ],
    check=False,
  )


def restore_own_workflows(workflows_source_branch: str, runner=run_cmd) -> None:
  """以自家主分支的 .github/workflows 覆蓋，並移除上游衝突工作流。"""
  runner(["git", "checkout", f"origin/{workflows_source_branch}", "--", ".github/workflows"], check=True)
  for wf_path in UPSTREAM_WORKFLOWS_TO_REMOVE:
    if Path(wf_path).exists():
      runner(["git", "rm", "-f", "--ignore-unmatch", wf_path], check=False)


def build_sync_commit_message(
  upstream_branch: str,
  upstream_sha: str,
  overlay_branch: str,
  overlay_sha: str,
) -> str:
  """建立帶有同步狀態 trailer 的 commit 訊息。"""
  return (
    f"sync: integrate {overlay_branch} onto sunnypilot/{upstream_branch}\n\n"
    f"Upstream-Ref: sunnypilot/{upstream_branch}\n"
    f"Upstream-SHA: {upstream_sha}\n"
    f"Overlay-Ref: {overlay_branch}\n"
    f"Overlay-SHA: {overlay_sha}\n"
  )


def build_conflict_pr_body(
  target_branch: str,
  upstream_branch: str,
  upstream_sha: str,
  overlay_branch: str,
  overlay_sha: str,
  conflicted_files: list[str],
) -> str:
  """建立 Conflict PR 說明內容（含衝突檔案清單與同步狀態 trailer）。"""
  files_md = "\n".join(f"- `{f}`" for f in conflicted_files) if conflicted_files else "- （請於 GitHub Conflict Editor 檢視）"
  return (
    f"## 上游自動整合發生衝突：`{target_branch}`\n\n"
    f"模式 A（以 `sunnypilot/{upstream_branch}` 為基底，3-way merge 疊加自家 `{overlay_branch}`）發生合併衝突，無法自動完成。\n\n"
    f"### 同步基準\n"
    f"- 上游分支：`sunnypilot/{upstream_branch}` (`{upstream_sha[:10]}`)\n"
    f"- 自家分支：`{overlay_branch}` (`{overlay_sha[:10]}`)\n\n"
    f"### 衝突檔案清單\n"
    f"{files_md}\n\n"
    f"### 手動解決步驟\n"
    f"1. 點擊下方的 **Resolve conflicts** 或於本機解決衝突。\n"
    f"2. 請保留 CandyPilot 的 `.github/workflows/` 設定，勿還原上游的 `sunnypilot-build-prebuilt.yaml`。\n"
    f"3. 合併此 PR 至 `{target_branch}` 後，系統會自動觸發 Prebuilt 建置。\n"
    f"4. 在上游或自家出現新的 commit 前，自動化排程不會覆蓋此次手動解決結果。\n\n"
    f"<!--\n"
    f"Upstream-SHA: {upstream_sha}\n"
    f"Overlay-SHA: {overlay_sha}\n"
    f"-->\n"
  )


def write_summary(summary_file: str, target_branch: str, outcome: str, detail: str) -> None:
  """寫入執行摘要至 GitHub Actions Step Summary。"""
  if not summary_file:
    return
  md = (
    f"### Upstream Sync: `{target_branch}`\n"
    f"- 結果：{outcome}\n"
    f"- 說明：{detail}\n\n"
  )
  with open(summary_file, "a", encoding="utf-8") as fh:
    fh.write(md)


def sync_upstream(
  repo: str,
  upstream_url: str,
  upstream_branch: str,
  overlay_branch: str,
  target_branch: str,
  workflows_source_branch: str,
  token: str,
  force: bool = False,
  summary_file: str = "",
) -> int:
  """執行完整 Mode A 上游同步流程。"""
  conflict_branch = f"conflict/{target_branch}"

  # 設定 authenticated origin 與 upstream remote
  run_cmd(["git", "remote", "set-url", "origin", f"https://x-access-token:{token}@github.com/{repo}.git"])
  remotes = run_cmd(["git", "remote"]).stdout.splitlines()
  if "upstream" in remotes:
    run_cmd(["git", "remote", "set-url", "upstream", upstream_url])
  else:
    run_cmd(["git", "remote", "add", "upstream", upstream_url])

  # 拉取必要分支
  run_cmd(["git", "fetch", "upstream", upstream_branch])
  run_cmd(["git", "fetch", "origin", overlay_branch])
  if workflows_source_branch != overlay_branch:
    run_cmd(["git", "fetch", "origin", workflows_source_branch])

  target_exists = get_remote_branch_exists("origin", target_branch)
  if target_exists:
    run_cmd(["git", "fetch", "origin", target_branch])

  upstream_sha = run_cmd(["git", "rev-parse", f"upstream/{upstream_branch}"]).stdout.strip()
  overlay_sha = run_cmd(["git", "rev-parse", f"origin/{overlay_branch}"]).stdout.strip()
  print(f"Upstream {upstream_branch}: {upstream_sha}")
  print(f"Overlay  {overlay_branch}: {overlay_sha}")

  # 1. 檢查目標分支是否已針對相同 (upstream_sha, overlay_sha) 完成整合或手動解衝突
  if target_exists:
    recorded = read_recorded_state_from_branch(f"origin/{target_branch}")
    if should_skip_sync(recorded, upstream_sha, overlay_sha, force=force):
      msg = f"上游 ({upstream_sha[:8]}) 與自家 ({overlay_sha[:8]}) 皆無新 commit，跳過同步以保留現有狀態。"
      print(msg)
      write_summary(summary_file, target_branch, "⏭️ 已是最新（跳過）", msg)
      return 0

  # 2. 檢查是否已有針對同一組 SHA 的開啟中 Conflict PR
  open_pr = find_open_conflict_pr(repo, target_branch, conflict_branch)
  if open_pr:
    pr_state = parse_sync_state(open_pr.get("body", ""))
    if should_skip_sync(pr_state, upstream_sha, overlay_sha, force=force):
      msg = f"已有等待手動解決的 Conflict PR #{open_pr['number']}，上游與自家尚無新 commit，暫停覆蓋。"
      print(msg)
      write_summary(summary_file, target_branch, "⏸️ 等待衝突處理", f"{msg} ({open_pr.get('url', '')})")
      return 0

  # 3. 嘗試模式 A：以上游為底 + 3-way merge 疊加自家分支
  run_cmd(["git", "checkout", "-B", target_branch, f"upstream/{upstream_branch}"])
  merge_res = run_cmd(["git", "merge", "--no-commit", "--no-ff", f"origin/{overlay_branch}"], check=False)

  if merge_res.returncode == 0:
    restore_own_workflows(workflows_source_branch)
    commit_msg = build_sync_commit_message(upstream_branch, upstream_sha, overlay_branch, overlay_sha)
    run_cmd(["git", "commit", "--allow-empty", "-m", commit_msg])
    run_cmd(["git", "push", "origin", target_branch, "--force", "--no-verify"])

    # 若先前有未關閉的舊 Conflict PR，因新版已可自動合併，自動留言並關閉
    if open_pr:
      run_cmd(
        [
          "gh",
          "pr",
          "close",
          str(open_pr["number"]),
          "--repo",
          repo,
          "--comment",
          f"上游 (`{upstream_sha[:8]}`) 與 `{overlay_branch}` (`{overlay_sha[:8]}`) 現已可自動乾淨合併，自動關閉此舊衝突 PR。",
        ],
        check=False,
      )

    msg = f"成功以 `sunnypilot/{upstream_branch}` (`{upstream_sha[:8]}`) 為底疊加 `{overlay_branch}` (`{overlay_sha[:8]}`) 並推送。"
    print(msg)
    write_summary(summary_file, target_branch, "✅ 整合成功", msg)
    return 0

  # 4. 發生合併衝突：先擷取衝突檔案清單再中止合併
  conflict_files_res = run_cmd(["git", "diff", "--name-only", "--diff-filter=U"], check=False)
  conflicted_files = [f.strip() for f in conflict_files_res.stdout.splitlines() if f.strip()]
  print(f"Merge conflict detected in {len(conflicted_files)} file(s): {conflicted_files}")

  run_cmd(["git", "merge", "--abort"], check=False)
  run_cmd(["git", "reset", "--hard", "HEAD"], check=False)

  # 若目標分支尚不存在於遠端，先以自家 overlay_branch 初始化目標分支，才能建立 PR
  if not target_exists:
    run_cmd(["git", "checkout", "-B", target_branch, f"origin/{overlay_branch}"])
    run_cmd(["git", "push", "origin", target_branch, "--no-verify"])

  # 建立 conflict/<target_branch> 分支（從上游最新 commit 出發，並附帶同步狀態 trailer 的空提交）
  run_cmd(["git", "checkout", "-B", conflict_branch, f"upstream/{upstream_branch}"])
  meta_msg = build_sync_commit_message(upstream_branch, upstream_sha, overlay_branch, overlay_sha)
  run_cmd(["git", "commit", "--allow-empty", "-m", meta_msg])
  run_cmd(["git", "push", "origin", conflict_branch, "--force", "--no-verify"])

  pr_title = f"[Conflict] Sync sunnypilot/{upstream_branch} + {overlay_branch} -> {target_branch}"
  pr_body = build_conflict_pr_body(
    target_branch=target_branch,
    upstream_branch=upstream_branch,
    upstream_sha=upstream_sha,
    overlay_branch=overlay_branch,
    overlay_sha=overlay_sha,
    conflicted_files=conflicted_files,
  )

  ensure_label_exists(repo, UPSTREAM_CONFLICT_LABEL)

  if open_pr:
    run_cmd(
      [
        "gh",
        "pr",
        "edit",
        str(open_pr["number"]),
        "--repo",
        repo,
        "--title",
        pr_title,
        "--body",
        pr_body,
      ]
    )
    pr_url = open_pr.get("url", f"#{open_pr['number']}")
    msg = f"偵測到合併衝突，已更新 Conflict PR：{pr_url}"
  else:
    create_res = run_cmd(
      [
        "gh",
        "pr",
        "create",
        "--repo",
        repo,
        "--base",
        target_branch,
        "--head",
        conflict_branch,
        "--title",
        pr_title,
        "--body",
        pr_body,
        "--label",
        UPSTREAM_CONFLICT_LABEL,
      ]
    )
    pr_url = create_res.stdout.strip()
    msg = f"偵測到合併衝突，已自動建立 Conflict PR：{pr_url}"

  print(msg)
  write_summary(summary_file, target_branch, "⚠️ 合併衝突（已開 PR）", msg)
  return 0


def main() -> int:
  parser = argparse.ArgumentParser(description="Mode A upstream sync with automatic Conflict PR management.")
  parser.add_argument("--repo", required=True, help="Repository full name (owner/repo).")
  parser.add_argument("--upstream-url", default="https://github.com/sunnypilot/sunnypilot.git", help="Upstream Git URL.")
  parser.add_argument("--upstream-branch", required=True, help="Upstream base branch.")
  parser.add_argument("--overlay-branch", required=True, help="Own overlay branch.")
  parser.add_argument("--target-branch", required=True, help="Target integrated branch.")
  parser.add_argument("--workflows-source-branch", default="master", help="Branch to restore .github/workflows from.")
  parser.add_argument("--summary-file", default="", help="Optional path to append Markdown summary.")
  parser.add_argument("--force", action="store_true", help="Force re-sync even if SHAs match.")
  args = parser.parse_args()

  token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN", "")
  if not token:
    print("Error: GITHUB_TOKEN or GH_TOKEN environment variable is required.", file=sys.stderr)
    return 1

  return sync_upstream(
    repo=args.repo,
    upstream_url=args.upstream_url,
    upstream_branch=args.upstream_branch,
    overlay_branch=args.overlay_branch,
    target_branch=args.target_branch,
    workflows_source_branch=args.workflows_source_branch,
    token=token,
    force=args.force,
    summary_file=args.summary_file,
  )


if __name__ == "__main__":
  sys.exit(main())
