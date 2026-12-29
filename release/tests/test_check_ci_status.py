#!/usr/bin/env python3
# MIT License - Copyright (c) 2026 Candy
"""release/ci/check_ci_status.py 單元測試."""

import sys
import unittest
from pathlib import Path

CI_DIR = Path(__file__).resolve().parent.parent / "ci"
if str(CI_DIR) not in sys.path:
  sys.path.insert(0, str(CI_DIR))

from check_ci_status import DEFAULT_REQUIRED_CHECKS, evaluate_check_runs, wait_for_required_checks


class TestCheckCiStatus(unittest.TestCase):
  def test_all_required_checks_passed_ignores_process_replay_failure(self):
    runs = [
      {"id": 1, "name": "static analysis", "status": "completed", "conclusion": "success"},
      {"id": 2, "name": "build release", "status": "completed", "conclusion": "success"},
      {"id": 3, "name": "unit tests", "status": "completed", "conclusion": "success"},
      {"id": 4, "name": "process replay", "status": "completed", "conclusion": "failure"},
    ]
    ev = evaluate_check_runs(runs)
    self.assertTrue(ev.passed)
    self.assertFalse(ev.pending)

  def test_uses_latest_rerun_by_id(self):
    runs = [
      {"id": 10, "name": "static analysis", "status": "completed", "conclusion": "failure"},
      {"id": 20, "name": "static analysis", "status": "completed", "conclusion": "success"},
      {"id": 11, "name": "build release", "status": "completed", "conclusion": "success"},
      {"id": 12, "name": "unit tests", "status": "completed", "conclusion": "success"},
    ]
    ev = evaluate_check_runs(runs)
    self.assertTrue(ev.passed)

  def test_failed_required_check(self):
    runs = [
      {"id": 1, "name": "static analysis", "status": "completed", "conclusion": "success"},
      {"id": 2, "name": "build release", "status": "completed", "conclusion": "failure"},
      {"id": 3, "name": "unit tests", "status": "completed", "conclusion": "success"},
    ]
    ev = evaluate_check_runs(runs)
    self.assertFalse(ev.passed)
    self.assertFalse(ev.pending)
    self.assertIn("build release", ev.reason)

  def test_pending_and_missing_checks(self):
    runs = [
      {"id": 1, "name": "static analysis", "status": "completed", "conclusion": "success"},
      {"id": 2, "name": "build release", "status": "in_progress", "conclusion": None},
    ]
    ev = evaluate_check_runs(runs)
    self.assertFalse(ev.passed)
    self.assertTrue(ev.pending)
    self.assertEqual(ev.details["unit tests"], "missing")

  def test_wait_polls_until_success(self):
    responses = [
      [{"id": 1, "name": "static analysis", "status": "in_progress", "conclusion": None}],
      [
        {"id": 1, "name": "static analysis", "status": "completed", "conclusion": "success"},
        {"id": 2, "name": "build release", "status": "completed", "conclusion": "success"},
        {"id": 3, "name": "unit tests", "status": "completed", "conclusion": "success"},
      ],
    ]
    idx = {"n": 0}
    now = {"t": 0.0}

    def fake_fetch(_repo, _sha, _token):
      res = responses[min(idx["n"], len(responses) - 1)]
      idx["n"] += 1
      return res

    def fake_sleep(sec):
      now["t"] += sec

    ev = wait_for_required_checks(
      repo="Candy0707/openpilot",
      sha="abcdef123456",
      token="tok",
      required_checks=DEFAULT_REQUIRED_CHECKS,
      timeout=120,
      poll_interval=10,
      fetcher=fake_fetch,
      sleeper=fake_sleep,
      clock=lambda: now["t"],
    )
    self.assertTrue(ev.passed)
    self.assertEqual(idx["n"], 2)


if __name__ == "__main__":
  unittest.main()
