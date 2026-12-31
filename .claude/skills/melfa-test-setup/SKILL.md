---
name: melfa-test-setup
description: Configure this PC for the melfa_ros2_driver test workspace - WSL distro, colcon workspace, ROS domains, and the RT ToolBox3 simulator address and project - by filling testing/setup/local.env. Use on a new PC, when RT ToolBox3 gets installed, or when a test stage says the setup is missing.
---

# melfa-test-setup

1. Read `testing/setup/questionnaire.md` and `testing/_shared/environment.md`.
2. If `testing/setup/local.env` doesn't exist, copy it from `testing/setup/local.env.example`. Keep it out of git.
3. Ask the questionnaire's questions a few at a time, and only those whose current value the user wants to change. Check what you can yourself: the distro (`wsl -l -v`), that `/opt/ros/jazzy` exists, that the workspace's `src/melfa_ros2_driver` links to this repository.
4. Write the answers into `local.env`. Set `RT_ENABLED=true` only when the user says RT ToolBox3 is installed and set up for ROS. Never set `RT_HOST_IS_SIMULATOR=true` unless the user states the address is a simulator on another PC.
5. Finish with a dry check: `_tools/in_wsl.sh new_run.py rt-toolbox3`, then `_tools/in_wsl.sh rt_preflight.py runs/<that run>` when RT ToolBox3 is configured, and report the result.
