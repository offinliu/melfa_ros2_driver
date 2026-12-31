# 03_mock - run robots on mock hardware

One job: start robots and cells on mock hardware and check they behave, each on its own.

## Inputs
- Working (this run): `../../runs/{run}/02_static/check.md`
- Reference (every run): `../../_shared/acceptance.yaml` (`controllers`, `tf`, `motion`)
- Reference (every run): `../../_shared/environment.md` (domains, process groups)
- Reference (every run): `../../../melfa_bringup/config/cells/`

Do NOT load: launch file sources, other stages, earlier runs.

## Process
Before this runtime stage, close all ROS/robot terminals, run `wsl.exe --shutdown`
from Windows PowerShell, restart WSL, verify `ros2 node list` is empty on
ROS_DOMAIN_ID=22, and run this stage in a separate Windows PowerShell call.

1. Run `_tools/in_wsl.sh mock.py runs/{run}`. It runs, one after another:
   - `rv2fr_control.launch.py` with defaults (the old command);
   - one rv4fr with namespace `rc1`, prefix `rc1_` and a pose;
   - the cells `two_different_models.yaml` and `two_same_models.yaml`;
   - the two-robot GPIO launch test of `melfa_io_controllers`.
2. For every robot: controllers in the expected state, joint names and finite positions, base pose in TF, then a small move of each robot while every other robot must stay still.

## Outputs
- `report.md`, `check.md`, `logs/` (one log per launch) -> `runs/{run}/03_mock/`

## Check
`mock.py` writes `check.md`: pass when every robot of every scenario passes every check and the GPIO launch test passes.
