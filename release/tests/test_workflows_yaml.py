#!/usr/bin/env python3
# MIT License - Copyright (c) 2026 Candy
"""驗證所有 GitHub Actions YAML 語法（支援有／無 PyYAML 環境）與關鍵觸發規則。"""

import unittest
from pathlib import Path

try:
  import yaml
except ImportError:
  yaml = None

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
WF_DIR = REPO_ROOT / ".github" / "workflows"


class TestWorkflowsYaml(unittest.TestCase):
  WORKFLOW_FILES = (
    "tests.yaml",
    "candypilot-master-dev-prep.yaml",
    "candypilot-release.yaml",
    "candypilot-upstream-sync.yaml",
    "candypilot-build-prebuilt.yaml",
  )

  def _read(self, name: str) -> str:
    path = WF_DIR / name
    self.assertTrue(path.is_file(), f"Missing workflow: {path}")
    text = path.read_text(encoding="utf-8")
    # YAML 禁止使用 Tab 縮排
    for idx, line in enumerate(text.splitlines(), 1):
      leading = line[: len(line) - len(line.lstrip(" \t"))]
      self.assertNotIn("\t", leading, f"Tab indentation found in {name}:{idx}")
    if yaml is not None:
      parsed = yaml.safe_load(text)
      self.assertIsInstance(parsed, dict, f"Invalid YAML mapping in {name}")
    return text

  def test_all_workflows_exist_and_are_valid_yaml(self):
    for name in self.WORKFLOW_FILES:
      text = self._read(name)
      self.assertIn("name:", text)
      self.assertIn("jobs:", text)

  def test_tests_yaml_triggers_all_dev_branches(self):
    text = self._read("tests.yaml")
    for branch in ("releases", "dev", "sunnypilot", "sunnypilot-dev"):
      self.assertIn(f"- {branch}", text)
    self.assertIn("branches-ignore:", text)

  def test_master_dev_prep_triggers_on_workflow_run(self):
    text = self._read("candypilot-master-dev-prep.yaml")
    self.assertIn("workflow_run:", text)
    self.assertIn('workflows: ["tests"]', text)
    self.assertIn("startsWith(github.event.workflow_run.head_branch, 'master-dev-')", text)

  def test_release_yaml_is_manual_only_and_uses_github_models(self):
    text = self._read("candypilot-release.yaml")
    self.assertIn("workflow_dispatch:", text)
    self.assertIn("models: read", text)
    self.assertIn("git merge --no-ff --no-commit", text)
    self.assertIn("TZ='Asia/Taipei' date '+%Y.%m.%d.%H.%M'", text)

  def test_upstream_sync_schedule_is_taiwan_monday_midnight(self):
    text = self._read("candypilot-upstream-sync.yaml")
    self.assertIn("cron: '0 16 * * 0'", text)
    self.assertIn("master-sunnypilot", text)
    self.assertIn("master-sunnypilot-dev", text)

  def test_build_prebuilt_covers_four_branches_and_removes_chestnut(self):
    text = self._read("candypilot-build-prebuilt.yaml")
    for branch in ("master", "master-dev", "master-sunnypilot", "master-sunnypilot-dev"):
      self.assertIn(branch, text)
    for target in ("releases", "dev", "sunnypilot", "sunnypilot-dev"):
      self.assertIn(f'NEW_BRANCH="{target}"', text)
    self.assertNotIn("prepare_chestnut:", text)
    self.assertNotIn("publish_chestnut:", text)
    self.assertNotIn("post-to-discourse", text)


if __name__ == "__main__":
  unittest.main()
