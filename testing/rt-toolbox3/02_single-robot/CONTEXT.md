# 02_single-robot - real driver moves one robot

One job: run the real MELFA hardware interface against one simulator instance and move the simulated robot.

## Inputs
- Working (this run): `../../runs/{run}/01_preflight/check.md`
- Reference (every run): `../../_shared/rt-toolbox3.md`
- Reference (every run): `../../_shared/acceptance.yaml` (`controllers`, `motion.simulator_revolute_step`, `rt_toolbox3`)

Do NOT load: offline stages, driver sources, earlier runs.

## Process
Before this runtime stage, close all ROS/robot terminals, run `wsl.exe --shutdown`
from Windows PowerShell, restart WSL, verify `ros2 node list` is empty on
ROS_DOMAIN_ID=22, reset/restart real-time external control, and run this stage
in a separate Windows PowerShell call.

1. Run `_tools/in_wsl.sh rt_single.py runs/{run}`. It launches `melfa_control.launch.py` with `use_fake_hardware:=false` on the first port, then checks controllers (including `gpio_controller`), joint states, base pose, a small move and back, the "System successfully started!" line, and the packet-lost count.
2. If the scripted checks pass, ask the person the report's "Person check" question and record it with `_tools/in_wsl.sh confirm.py runs/{run} 02_single-robot "<what they saw>"` (or `--reject`).

## Outputs
- `report.md`, `check.md`, `logs/` -> `runs/{run}/02_single-robot/`

## Check
A person confirms the simulated arm in RT ToolBox3 moved by a small step on every joint and back, without an alarm.
