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

"""CandyPilot 發布工具:更新 version.h 並呼叫 GitHub Models 生成繁體中文 CHANGELOG.md.

依據需求:
- 版本號格式:yyyy.mm.dd.hh.mm(台灣時間 UTC+8)
- CHANGELOG 標題:CandyPilot Version yyyy.mm.dd.hh.mm (yyyy-mm-dd)
- 提供給 AI 的上下文:完整 commit 列表與變更檔案清單(不包含程式碼 diff)
- 若 GitHub Models API 暫時不可用,自動降級為條列式 commit 與檔案變更清單,不中斷發布
"""

import argparse
import json
import os
import subprocess
import sys
import urllib.error
import urllib.request
from pathlib import Path

GITHUB_MODELS_ENDPOINT = "https://models.github.ai/inference/chat/completions"


def collect_git_changes(base_ref: str, head_ref: str) -> tuple[list[str], list[str]]:
  """收集 base_ref..head_ref 的完整 commit 列表與變更檔案清單(不含程式碼 diff)."""
  log_proc = subprocess.run(
    ["git", "log", f"{base_ref}..{head_ref}", "--no-merges", "--pretty=format:- %h %s (%an)"],
    capture_output=True,
    text=True,
    check=True,
  )
  commits = [line.strip() for line in log_proc.stdout.splitlines() if line.strip()]

  files_proc = subprocess.run(
    ["git", "diff", "--name-status", f"{base_ref}..{head_ref}"],
    capture_output=True,
    text=True,
    check=True,
  )
  changed_files = [line.strip() for line in files_proc.stdout.splitlines() if line.strip()]
  return commits, changed_files


def build_prompt(version: str, release_date: str, commits: list[str], changed_files: list[str]) -> str:
  """組裝送交 GitHub Models 的繁體中文摘要提示詞."""
  commits_block = "\n".join(commits) if commits else "- (無獨立 commit)"
  files_block = "\n".join(changed_files) if changed_files else "(無檔案變更)"

  return (
    "請根據以下 CandyPilot(openpilot / sunnypilot 分支)的完整 commit 列表與變更檔案清單,"
    "撰寫精簡清楚、專業易讀的「繁體中文」版本更新日誌內容.\n"
    "格式規範:\n"
    "1. 不要輸出版本標題行(標題將由腳本自動補上),直接輸出條列內容即可.\n"
    "2. 請使用 `* ` 作為第一層分類(例如:`* 新增功能`、`* 優化與調整`、`* 問題修正`、`* CI 與維護`),"
    "第二層項目使用 `  * ` 條列.\n"
    "3. 僅描述實際出現在清單中的變更,不可憑空杜撰未提及的功能.\n"
    "4. 語氣務實精練,適合車主與開發者快速掌握本次更新重點.\n\n"
    f"版本:{version} ({release_date})\n\n"
    f"### Commit 列表\n{commits_block}\n\n"
    f"### 變更檔案清單\n{files_block}\n"
  )


def build_fallback_body(commits: list[str], changed_files: list[str]) -> str:
  """當 AI 呼叫失敗時的備援更新日誌內容."""
  lines = ["* 更新項目"]
  if commits:
    for item in commits:
      cleaned = item[2:].strip() if item.startswith("- ") else item
      lines.append(f"  * {cleaned}")
  else:
    lines.append("  * 整合 master-dev 測試變更")

  if changed_files:
    lines.append(f"* 變更檔案摘要(共 {len(changed_files)} 個檔案)")
    for entry in changed_files[:30]:
      lines.append(f"  * `{entry}`")
    if len(changed_files) > 30:
      lines.append(f"  * ...其餘 {len(changed_files) - 30} 個檔案")

  return "\n".join(lines)


def call_github_models(prompt: str, token: str, model: str = "openai/gpt-4.1") -> str:
  """呼叫 GitHub Models Chat Completions API 取得繁體中文摘要."""
  payload = {
    "model": model,
    "messages": [
      {
        "role": "system",
        "content": "你是 CandyPilot ADAS 專案的資深版本發布工程師,專門以繁體中文整理準確、精練的 CHANGELOG.",
      },
      {"role": "user", "content": prompt},
    ],
    "temperature": 0.2,
  }
  data = json.dumps(payload).encode("utf-8")
  req = urllib.request.Request(
    GITHUB_MODELS_ENDPOINT,
    data=data,
    method="POST",
    headers={
      "Accept": "application/vnd.github+json",
      "Authorization": f"Bearer {token}",
      "Content-Type": "application/json",
      "X-GitHub-Api-Version": "2022-11-28",
      "User-Agent": "CandyPilot-Release",
    },
  )
  with urllib.request.urlopen(req, timeout=60) as resp:
    body = json.loads(resp.read().decode("utf-8"))

  choices = body.get("choices", [])
  if not choices:
    raise ValueError("GitHub Models returned empty choices")
  content = (choices[0].get("message", {}).get("content") or "").strip()
  if not content:
    raise ValueError("GitHub Models returned empty message content")
  return content


def format_changelog_entry(version: str, release_date: str, body: str) -> str:
  """將版本標題與內文組裝為符合現有 CHANGELOG.md 風格的區塊."""
  header = f"CandyPilot Version {version} ({release_date})"
  underline = "========================"
  return f"{header}\n{underline}\n{body.strip()}\n"


def update_version_header(version_file: Path, version: str) -> None:
  """更新 openpilot/sunnypilot/common/version.h 的 SUNNYPILOT_VERSION."""
  version_file.parent.mkdir(parents=True, exist_ok=True)
  version_file.write_text(f'#define SUNNYPILOT_VERSION "{version}"\n', encoding="utf-8", newline="\n")


def prepend_changelog(changelog_file: Path, entry_text: str) -> None:
  """將新版本更新日誌插入至 CHANGELOG.md 最頂部."""
  existing = changelog_file.read_text(encoding="utf-8") if changelog_file.exists() else ""
  updated = entry_text.rstrip() + "\n\n" + existing.lstrip("\n") if existing.strip() else entry_text.rstrip() + "\n"
  changelog_file.write_text(updated, encoding="utf-8", newline="\n")


def generate_entry(
  base_ref: str,
  head_ref: str,
  version: str,
  release_date: str,
  token: str,
  model: str = "openai/gpt-4.1",
  collector=collect_git_changes,
  ai_caller=call_github_models,
) -> tuple[str, bool]:
  """產生完整 CHANGELOG 區塊,回傳 (entry_text, used_ai)."""
  commits, changed_files = collector(base_ref, head_ref)
  prompt = build_prompt(version, release_date, commits, changed_files)

  used_ai = False
  if token:
    try:
      ai_body = ai_caller(prompt, token, model)
      used_ai = True
      body = ai_body
    except (urllib.error.URLError, ValueError, KeyError, TimeoutError) as exc:
      print(f"Warning: GitHub Models call failed ({exc}); using fallback changelog.", file=sys.stderr)
      body = build_fallback_body(commits, changed_files)
  else:
    print("Warning: GITHUB_TOKEN not set; using fallback changelog.", file=sys.stderr)
    body = build_fallback_body(commits, changed_files)

  return format_changelog_entry(version, release_date, body), used_ai


def main() -> int:
  parser = argparse.ArgumentParser(description="Generate CandyPilot release notes and update version.h.")
  parser.add_argument("--base-ref", default="origin/master", help="Base ref for diff collection.")
  parser.add_argument("--head-ref", default="origin/master-dev", help="Head ref for diff collection.")
  parser.add_argument("--version", required=True, help="Release version (yyyy.mm.dd.hh.mm).")
  parser.add_argument("--release-date", required=True, help="Release date (yyyy-mm-dd).")
  parser.add_argument("--version-file", default="openpilot/sunnypilot/common/version.h", help="Path to version.h.")
  parser.add_argument("--changelog-file", default="CHANGELOG.md", help="Path to CHANGELOG.md.")
  parser.add_argument("--model", default="openai/gpt-4.1", help="GitHub Models model identifier.")
  parser.add_argument("--only-collect-output", default="", help="Only generate entry and save to this file.")
  parser.add_argument("--apply-entry", default="", help="Apply pre-generated entry file to version.h and CHANGELOG.md.")
  parser.add_argument("--summary-file", default="", help="Optional path to append Markdown summary.")
  args = parser.parse_args()

  if args.apply_entry:
    entry_text = Path(args.apply_entry).read_text(encoding="utf-8")
    update_version_header(Path(args.version_file), args.version)
    prepend_changelog(Path(args.changelog_file), entry_text)
    print(f"Applied version {args.version} to {args.version_file} and {args.changelog_file}.")
    return 0

  token = os.environ.get("GITHUB_TOKEN", "")
  entry_text, used_ai = generate_entry(
    base_ref=args.base_ref,
    head_ref=args.head_ref,
    version=args.version,
    release_date=args.release_date,
    token=token,
    model=args.model,
  )

  if args.only_collect_output:
    Path(args.only_collect_output).write_text(entry_text, encoding="utf-8", newline="\n")
  else:
    update_version_header(Path(args.version_file), args.version)
    prepend_changelog(Path(args.changelog_file), entry_text)

  if args.summary_file:
    mode_label = f"GitHub Models ({args.model})" if used_ai else "Fallback(Commit/檔案清單)"
    summary = (
      f"## CandyPilot Release `{args.version}`\n\n"
      f"- 來源:`{args.head_ref}` → `{args.base_ref}`\n"
      f"- CHANGELOG 生成方式:{mode_label}\n\n"
      f"```markdown\n{entry_text.strip()}\n```\n"
    )
    with open(args.summary_file, "a", encoding="utf-8") as fh:
      fh.write(summary)

  return 0


if __name__ == "__main__":
  sys.exit(main())
