#!/usr/bin/env python3
# MIT License - Copyright (c) 2026 Candy
"""release/ci/generate_release_notes.py 單元測試."""

import sys
import tempfile
import unittest
import urllib.error
from pathlib import Path

CI_DIR = Path(__file__).resolve().parent.parent / "ci"
if str(CI_DIR) not in sys.path:
  sys.path.insert(0, str(CI_DIR))

from generate_release_notes import (
  build_prompt,
  generate_entry,
  prepend_changelog,
  update_version_header,
)


class TestGenerateReleaseNotes(unittest.TestCase):
  def test_prompt_contains_commits_and_files_without_code_diff(self):
    prompt = build_prompt(
      version="2026.12.28.13.30",
      release_date="2026-12-28",
      commits=["- abc1234 feat: tune lateral delay (Candy)"],
      changed_files=["M\topenpilot/selfdrive/controls/controlsd.py"],
    )
    self.assertIn("abc1234", prompt)
    self.assertIn("controlsd.py", prompt)
    self.assertIn("繁體中文", prompt)

  def test_generate_entry_with_ai_success(self):
    entry, used_ai = generate_entry(
      base_ref="origin/master",
      head_ref="origin/master-dev",
      version="2026.12.28.13.30",
      release_date="2026-12-28",
      token="fake-token",
      collector=lambda _b, _h: (["- abc1234 feat: test"], ["M\ta.py"]),
      ai_caller=lambda _p, _t, _m: "* 新增功能\n  * 測試功能上線",
    )
    self.assertTrue(used_ai)
    self.assertTrue(entry.startswith("CandyPilot Version 2026.12.28.13.30 (2026-12-28)\n========================\n"))
    self.assertIn("測試功能上線", entry)

  def test_generate_entry_fallback_on_api_error(self):
    def failing_ai(_p, _t, _m):
      raise urllib.error.URLError("network down")

    entry, used_ai = generate_entry(
      base_ref="origin/master",
      head_ref="origin/master-dev",
      version="2026.12.28.13.30",
      release_date="2026-12-28",
      token="fake-token",
      collector=lambda _b, _h: (["- abc1234 fix: bug"], ["M\tb.py"]),
      ai_caller=failing_ai,
    )
    self.assertFalse(used_ai)
    self.assertIn("abc1234 fix: bug", entry)
    self.assertIn("b.py", entry)

  def test_update_version_and_prepend_changelog(self):
    with tempfile.TemporaryDirectory() as tmp:
      ver_path = Path(tmp) / "version.h"
      cl_path = Path(tmp) / "CHANGELOG.md"
      cl_path.write_text("sunnypilot Version 2026.003.000 (2026-12-27)\n========================\n* old\n", encoding="utf-8")

      update_version_header(ver_path, "2026.12.28.13.30")
      self.assertEqual(ver_path.read_text(encoding="utf-8"), '#define SUNNYPILOT_VERSION "2026.12.28.13.30"\n')

      prepend_changelog(cl_path, "CandyPilot Version 2026.12.28.13.30 (2026-12-28)\n========================\n* 新增功能\n")
      content = cl_path.read_text(encoding="utf-8")
      self.assertTrue(content.startswith("CandyPilot Version 2026.12.28.13.30 (2026-12-28)"))
      self.assertIn("sunnypilot Version 2026.003.000", content)


if __name__ == "__main__":
  unittest.main()
