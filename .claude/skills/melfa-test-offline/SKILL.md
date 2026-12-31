---
name: melfa-test-offline
description: Test the melfa_ros2_driver packages without a robot connection (build warnings, xacro and cell-file checks, mock hardware, Gazebo) in WSL, stage by stage with pass/fail gates. Use when asked to test, verify or check a change to this repo without RT ToolBox3 or a real robot. Optional argument - a stage (01_build, 02_static, 03_mock, 04_gazebo) or an existing run folder.
---

# melfa-test-offline

1. Read `testing/AGENTS.md`, then `testing/CONTEXT.md`. Work from `testing/`.
2. Unless the user named an existing run, start one: `_tools/in_wsl.sh new_run.py offline`.
3. Run the stages in order from `offline/01_build`. For each: read its `CONTEXT.md` (only that stage's), run its command, then read `runs/<run>/<stage>/check.md`.
4. Stop at the first `check.md` that does not start with `pass`: report the failing checks from its `report.md` and point at the log. Don't fix code or re-run with looser thresholds unless the user asks.
5. If the user named a single stage, run only that one; its script refuses if the previous stage hasn't passed in that run.
6. End with `_tools/in_wsl.sh status.py` and summarise each stage's verdict, plus the run folder path.

Long stages (`03_mock`, `04_gazebo`) take several minutes; run them in the background and wait for completion rather than polling.
