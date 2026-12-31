# 04_multi-robot - two simulators, isolated robots

One job: run a two-robot cell against two simulator instances and check motion and GPIOs never cross between robots.

## Inputs
- Working (this run): `../../runs/{run}/03_gpio/check.md`
- Reference (every run): `../../_shared/rt-toolbox3.md` (one port per instance)
- Reference (every run): `../../_shared/acceptance.yaml` (`motion`, `rt_toolbox3`)

Do NOT load: offline stages, the cell launch source, earlier runs.

## Process
Before this runtime stage, close all ROS/robot terminals, run `wsl.exe --shutdown`
from Windows PowerShell, restart WSL, verify `ros2 node list` is empty on
ROS_DOMAIN_ID=22, reset/restart both real-time external control endpoints, and
run this stage in a separate Windows PowerShell call.

1. Needs two ports in `RT_PORTS` and two RT ToolBox3 instances; otherwise the stage fails and says so.
2. Run `_tools/in_wsl.sh rt_multi.py runs/{run}`. It writes `rt_cell.yaml` (rc1 and rc2, `hardware.type: real`, one port each), launches `melfa_cell.launch.py` with it, runs the robot checks with each robot moving while the other stays still, then writes the hand outputs of each robot and checks the other robot's outputs did not change.
3. If the scripted checks pass, `check.md` reads `pass`. The visual
   multi-simulator check is optional because automated motion, stillness and
   GPIO isolation checks are the pass/fail criterion.
4. If the person chooses to perform the visual check, ask whether each
   simulator showed only its own robot moving and only its own outputs
   changing. Record a positive optional confirmation with
   `_tools/in_wsl.sh confirm.py runs/{run} 04_multi-robot --optional
   "<what they saw>"`. A negative optional result is not a scripted failure;
   record it with `--optional --reject "<what was wrong>"`.

## Outputs
- `report.md`, `check.md`, `rt_cell.yaml`, `logs/` -> `runs/{run}/04_multi-robot/`

## Check
Automated motion, stillness and GPIO isolation checks pass. A person visual
check is optional; a positive confirmation is recorded without changing the
automated `pass` verdict.
