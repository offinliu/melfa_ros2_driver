---
name: melfa-test-status
description: Report which melfa_ros2_driver test runs passed or failed, per commit and stage, from the testing/runs folders. Use when asked about test status, what was tested, or whether a commit passed.
---

# melfa-test-status

1. From `testing/`, run `_tools/in_wsl.sh status.py`. It rebuilds `runs/_index.md` from every run's `check.md` files; never edit that file by hand.
2. Report, newest first: run, pipeline, commit, whether it had uncommitted changes, and each stage's verdict.
3. For a failed stage the user asks about, read that stage's `report.md` (not the logs) and summarise its failing rows.
4. Say which pipeline and stage would run next for the current commit (see `testing/AGENTS.md`, "Route by what just happened").
