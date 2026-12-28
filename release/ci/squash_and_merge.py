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

"""以 squash 方式將指定分支合併至目標分支，並區分無差異與合併衝突的退出碼。"""

import argparse
import subprocess
import sys

# 明確定義退出碼，供上層自動化腳本區分執行結果
EXIT_SUCCESS = 0
EXIT_ERROR = 1
EXIT_NO_DIFF = 2
EXIT_CONFLICT = 3


def run_git_command(command: list[str], check: bool = True) -> subprocess.CompletedProcess:
  """執行 git 命令並回傳 CompletedProcess；若 check=True 且失敗則結束程式。"""
  print(f"Running: {' '.join(command)}")
  result = subprocess.run(command, capture_output=True, text=True)
  if check and result.returncode != 0:
    if result.stdout.strip():
      print(result.stdout.strip())
    if result.stderr.strip():
      print(result.stderr.strip(), file=sys.stderr)
    sys.exit(result.returncode)
  return result


def squash_merge_branches(base: str, target: str, branches: list[str], title: str | None = None) -> int:
  """將多個分支依序以 squash 方式合併至 target 分支。

  回傳值：
    EXIT_SUCCESS (0): 至少有一個分支成功產生新提交。
    EXIT_NO_DIFF (2): 合併後工作區與目標分支完全無差異（例如該分支變更已進入 master）。
    EXIT_CONFLICT (3): 發生合併衝突並已自動還原工作區。
  """
  # 先確保切到 target 分支；若尚不存在則從 base 建立
  branch_list = run_git_command(["git", "branch", "--format=%(refname:short)"], check=False).stdout
  branch_names = [line.strip() for line in branch_list.splitlines() if line.strip()]
  if target in branch_names:
    run_git_command(["git", "checkout", target])
  else:
    run_git_command(["git", "checkout", base])
    run_git_command(["git", "checkout", "-b", target])

  committed_any = False

  for branch in branches:
    print(f"Merging branch '{branch}' with a squash merge.")
    merge_res = run_git_command(["git", "merge", "--squash", branch], check=False)
    if merge_res.returncode != 0:
      if merge_res.stdout.strip():
        print(merge_res.stdout.strip())
      if merge_res.stderr.strip():
        print(merge_res.stderr.strip(), file=sys.stderr)
      # 衝突時還原暫存區與工作區，確保不污染後續分支合併
      run_git_command(["git", "reset", "--hard", "HEAD"], check=False)
      run_git_command(["git", "clean", "-fd"], check=False)
      return EXIT_CONFLICT

    # 檢查暫存區是否有實際檔案差異，避免空提交報錯
    diff_res = run_git_command(["git", "diff", "--cached", "--quiet"], check=False)
    if diff_res.returncode == 0:
      print(f"No diff after squashing branch '{branch}' (already merged or identical). Skipping commit.")
      continue

    commit_message = title or f"Squashed merge of branch '{branch}'"
    run_git_command(["git", "commit", "-m", commit_message])
    committed_any = True

  if not committed_any:
    return EXIT_NO_DIFF

  print(f"All branches have been merged with squashed commits into '{target}'.")
  return EXIT_SUCCESS


def main() -> int:
  parser = argparse.ArgumentParser(description="Merge multiple branches with squash merges.")
  parser.add_argument("--base", required=True, help="The base branch name from which the target branch will be created.")
  parser.add_argument("--target", required=True, help="The target branch name to merge into.")
  parser.add_argument("--title", required=False, help="Title for the commit.")
  parser.add_argument("branches", nargs="+", help="List of branch names to merge into the target branch.")
  args = parser.parse_args()

  return squash_merge_branches(args.base, args.target, args.branches, args.title)


if __name__ == "__main__":
  sys.exit(main())
