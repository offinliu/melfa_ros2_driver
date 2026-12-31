# 04_multi-robot - two simulators, isolated robots

One job: run a two-robot cell against two simulator instances and check motion and GPIOs never cross between robots.

## Inputs
- Working (this run): `../../runs/{run}/03_gpio/check.md`
- Reference (every run): `../../_shared/rt-toolbox3.md` (one port per instance)
- Reference (every run): `../../_shared/acceptance.yaml` (`motion`, `rt_toolbox3`)

Do NOT load: offline stages, the cell launch source, earlier runs.

## Process
1. Needs two ports in `RT_PORTS` and two RT ToolBox3 instances; otherwise the stage fails and says so.
2. Run `_tools/in_wsl.sh rt_multi.py runs/{run}`. It writes `rt_cell.yaml` (rc1 and rc2, `hardware.type: real`, one port each), launches `melfa_cell.launch.py` with it, runs the robot checks with each robot moving while the other stays still, then writes the hand outputs of each robot and checks the other robot's outputs did not change.
3. If the scripted checks pass, ask the person the report's "Person check" question and record it with `_tools/in_wsl.sh confirm.py runs/{run} 04_multi-robot "<what they saw>"` (or `--reject`).

## Outputs
- `report.md`, `check.md`, `rt_cell.yaml`, `logs/` -> `runs/{run}/04_multi-robot/`

## Check
A person confirms each RT ToolBox3 instance showed only its own robot moving and only its own outputs changing.
