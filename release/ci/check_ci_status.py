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

"""檢查指定 Commit SHA 的 GitHub Check Runs 驗證狀態.

認定「通過驗證」的必過檢查項目(對應 tests.yaml):
  - static analysis : 語法與靜態檢查無報錯
  - build release   : 建置與啟動檢查正常無錯誤
  - unit tests      : 單元測試通過、無 crash
"""

import argparse
import json
import os
import sys
import time
import urllib.error
import urllib.request
from dataclasses import dataclass

DEFAULT_REQUIRED_CHECKS: tuple[str, ...] = (
  "static analysis",
  "build release",
  "unit tests",
)


@dataclass(frozen=True)
class CheckEvaluation:
  """單一 Commit 的檢查評估結果."""
  passed: bool
  pending: bool
  reason: str
  details: dict[str, str]


def fetch_check_runs(repo: str, sha: str, token: str) -> list[dict]:
  """呼叫 GitHub REST API 取得指定 commit 的所有 Check Runs(自動處理分頁)."""
  all_runs: list[dict] = []
  page = 1
  while True:
    url = f"https://api.github.com/repos/{repo}/commits/{sha}/check-runs?per_page=100&page={page}"
    req = urllib.request.Request(
      url,
      headers={
        "Accept": "application/vnd.github+json",
        "Authorization": f"Bearer {token}",
        "X-GitHub-Api-Version": "2022-11-28",
        "User-Agent": "CandyPilot-CI",
      },
    )
    with urllib.request.urlopen(req, timeout=30) as resp:
      payload = json.loads(resp.read().decode("utf-8"))
    runs = payload.get("check_runs", [])
    all_runs.extend(runs)
    if len(runs) < 100:
      break
    page += 1
  return all_runs


def evaluate_check_runs(
  check_runs: list[dict],
  required_checks: tuple[str, ...] = DEFAULT_REQUIRED_CHECKS,
) -> CheckEvaluation:
  """依據必過清單評估 Check Runs 列表.

  若同一名稱有多筆執行紀錄(例如重新執行 Rerun),以 id 最大(最新建立)者為準.
  """
  latest_by_name: dict[str, dict] = {}
  for run in check_runs:
    name = run.get("name", "")
    if not name:
      continue
    prev = latest_by_name.get(name)
    if prev is None or int(run.get("id", 0)) >= int(prev.get("id", 0)):
      latest_by_name[name] = run

  details: dict[str, str] = {}
  missing: list[str] = []
  in_progress: list[str] = []
  failed: list[str] = []

  for req_name in required_checks:
    run = latest_by_name.get(req_name)
    if run is None:
      details[req_name] = "missing"
      missing.append(req_name)
      continue

    status = run.get("status", "")
    conclusion = run.get("conclusion") or ""
    if status != "completed":
      details[req_name] = f"pending({status or 'unknown'})"
      in_progress.append(req_name)
    elif conclusion == "success":
      details[req_name] = "success"
    else:
      details[req_name] = f"failed({conclusion or 'unknown'})"
      failed.append(f"{req_name}={conclusion or 'unknown'}")

  if failed:
    return CheckEvaluation(
      passed=False,
      pending=False,
      reason=f"Required checks failed: {', '.join(failed)}",
      details=details,
    )
  if in_progress or missing:
    parts = []
    if in_progress:
      parts.append(f"in progress: {', '.join(in_progress)}")
    if missing:
      parts.append(f"not started/missing: {', '.join(missing)}")
    return CheckEvaluation(
      passed=False,
      pending=True,
      reason="; ".join(parts),
      details=details,
    )

  return CheckEvaluation(
    passed=True,
    pending=False,
    reason="All required checks passed",
    details=details,
  )


def wait_for_required_checks(
  repo: str,
  sha: str,
  token: str,
  required_checks: tuple[str, ...] = DEFAULT_REQUIRED_CHECKS,
  timeout: int = 2700,
  poll_interval: int = 30,
  fetcher=fetch_check_runs,
  sleeper=time.sleep,
  clock=time.monotonic,
) -> CheckEvaluation:
  """輪詢等待必過檢查完成,若明確失敗或超時即提前返回."""
  deadline = clock() + timeout
  last_eval = CheckEvaluation(False, True, "Not checked yet", {})

  while True:
    runs = fetcher(repo, sha, token)
    last_eval = evaluate_check_runs(runs, required_checks)
    print(f"[check_ci_status] sha={sha[:8]} passed={last_eval.passed} pending={last_eval.pending} -> {last_eval.reason}")

    if last_eval.passed or not last_eval.pending:
      return last_eval

    if clock() >= deadline:
      return CheckEvaluation(
        passed=False,
        pending=True,
        reason=f"Timed out after {timeout}s ({last_eval.reason})",
        details=last_eval.details,
      )

    sleeper(poll_interval)


def main() -> int:
  parser = argparse.ArgumentParser(description="Verify GitHub Check Runs for CandyPilot CI.")
  parser.add_argument("--repo", required=True, help="Repository full name (owner/repo).")
  parser.add_argument("--sha", required=True, help="Commit SHA to inspect.")
  parser.add_argument(
    "--required-check",
    action="append",
    dest="required_checks",
    help="Required check name (may be specified multiple times).",
  )
  parser.add_argument("--wait", action="store_true", help="Poll until required checks complete.")
  parser.add_argument("--timeout", type=int, default=2700, help="Max wait seconds when --wait is set.")
  parser.add_argument("--poll-interval", type=int, default=30, help="Seconds between polls.")
  args = parser.parse_args()

  token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN", "")
  if not token:
    print("Error: GITHUB_TOKEN or GH_TOKEN environment variable is required.", file=sys.stderr)
    return 1

  required = tuple(args.required_checks) if args.required_checks else DEFAULT_REQUIRED_CHECKS

  try:
    if args.wait:
      result = wait_for_required_checks(
        repo=args.repo,
        sha=args.sha,
        token=token,
        required_checks=required,
        timeout=args.timeout,
        poll_interval=args.poll_interval,
      )
    else:
      runs = fetch_check_runs(args.repo, args.sha, token)
      result = evaluate_check_runs(runs, required)
      print(f"[check_ci_status] sha={args.sha[:8]} passed={result.passed} -> {result.reason}")
  except urllib.error.URLError as exc:
    print(f"Error querying GitHub API: {exc}", file=sys.stderr)
    return 1

  return 0 if result.passed else 1


if __name__ == "__main__":
  sys.exit(main())
