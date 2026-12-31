---
name: melfa-test-rt
description: Test the melfa_ros2_driver real hardware interface and GPIO controller against the Mitsubishi RT ToolBox3 simulator on Windows, stage by stage, with the person confirming what RT ToolBox3 shows. Use when asked to test with RT ToolBox3 or the simulator. Optional argument - a stage (01_preflight, 02_single-robot, 03_gpio, 04_multi-robot) or an existing run folder.
---

# melfa-test-rt

1. Read `testing/AGENTS.md`, then `testing/CONTEXT.md` and `testing/_shared/rt-toolbox3.md`. Work from `testing/`.
2. These stages move a robot and write outputs. Only ever drive the RT ToolBox3 simulator: never change `RT_HOST` or set `RT_HOST_IS_SIMULATOR` yourself to reach another address.
3. Unless the user named an existing run, start one: `_tools/in_wsl.sh new_run.py rt-toolbox3`.
4. Run the stages in order from `rt-toolbox3/01_preflight`. For each: read its `CONTEXT.md`, run its command, read `check.md`.
5. When `check.md` reads `fail: waiting for person check (...)`, ask the user exactly that question and wait. Record their answer with `_tools/in_wsl.sh confirm.py runs/<run> <stage> "<their words>"`, or `--reject "<their words>"` if they saw something else. Never confirm on their behalf.
6. Stop at the first stage that does not pass and report why from its `report.md`. If preflight fails because RT ToolBox3 is not set up, say so and point to `setup/questionnaire.md`.
7. End with `_tools/in_wsl.sh status.py` and summarise.
