# 04_gazebo - run robots in Gazebo

One job: run one robot, then a two-robot cell, in headless Gazebo and check them like 03_mock.

## Inputs
- Working (this run): `../../runs/{run}/03_mock/check.md`
- Reference (every run): `../../_shared/acceptance.yaml` (`controllers.gazebo_startup_timeout`, `tf`, `motion`)
- Reference (every run): `../../../melfa_bringup/config/cells/two_robots_sim.yaml`

Do NOT load: Gazebo or launch sources, other stages, earlier runs.

## Process
Before this runtime stage, close all ROS/robot terminals, run `wsl.exe --shutdown`
from Windows PowerShell, restart WSL, verify `ros2 node list` is empty on
ROS_DOMAIN_ID=22, and run this stage in a separate Windows PowerShell call.

1. Run `_tools/in_wsl.sh gazebo.py runs/{run}`. Gazebo runs headless (`-s`) in its own `GZ_PARTITION`.
2. Scenarios: `rv4fr_control.launch.py use_sim:=true`, then `melfa_cell.launch.py cell:=two_robots_sim.yaml`. Each must show its models in the Gazebo world and pass the robot checks of 03_mock. Simulated robots have no GPIOs.

## Outputs
- `report.md`, `check.md`, `logs/` -> `runs/{run}/04_gazebo/`

## Check
`gazebo.py` writes `check.md`: pass when both scenarios pass every check. This is the last offline stage: a pass here means the commit is ready for the rt-toolbox3 pipeline.
