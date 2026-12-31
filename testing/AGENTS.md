# MELFA test workspace

Tests the melfa_ros2_driver packages on ROS 2 Jazzy in WSL; each run leaves a folder of reports and pass/fail checks under `runs/`.

## Where things live

| Folder | What it holds |
|---|---|
| [CONTEXT.md](CONTEXT.md) | both pipelines on one screen, and how a run moves through them |
| `offline/` | pipeline without a robot connection: build, static checks, mock hardware, Gazebo |
| `rt-toolbox3/` | pipeline against the RT ToolBox3 simulator on Windows: real driver, GPIOs |
| `_shared/` | reference every run reads: environment, acceptance thresholds, simulator rules |
| `_templates/` | `run.md`, copied into every new run folder |
| `_tools/` | the scripts each stage runs; `in_wsl.sh` runs any of them inside WSL |
| `setup/` | one-time machine configuration (`local.env`, not committed) |
| `runs/` | product: one folder per run (not committed); `runs/_index.md` is generated |

## Route by what just happened

| If | Go to | Then stop at |
|---|---|---|
| first time on this PC | [setup/questionnaire.md](setup/questionnaire.md) | `setup/local.env` written |
| testing a change without a robot | [offline/01_build](offline/01_build/CONTEXT.md) | each stage's check |
| testing against RT ToolBox3 | [rt-toolbox3/01_preflight](rt-toolbox3/01_preflight/CONTEXT.md) | each stage's check |
| a stage's check passed | next numbered stage of that pipeline | its check |
| asked for status | run `_tools/in_wsl.sh status.py`, read `runs/_index.md` | report it |

Commands are run from this folder (`testing/`): `_tools/in_wsl.sh <script> [args]`.

## The one rule

Nothing moves to the next stage until the last one's `check.md` starts with `pass`.

## Mandatory shared-domain runtime protocol

Offline runtime tests use `OFFLINE_DOMAIN`; RT ToolBox3 runtime tests use
`RT_DOMAIN`. Both values come from `setup/local.env`.
Before every runtime stage (`offline/03_mock`, `offline/04_gazebo`,
`rt-toolbox3/02_single-robot`, `rt-toolbox3/03_gpio`,
`rt-toolbox3/04_multi-robot`):

1. Close every WSL terminal that has run ROS or robot-connected commands.
2. Close every Windows terminal running ROS, MoveIt, RViz, `ros2 topic`,
   `ros2 service`, or robot launch commands.
3. From Windows PowerShell, run `wsl.exe --shutdown`.
4. Start WSL and verify the configured domain is empty:
   `wsl.exe -d <WSL_DISTRO> -- bash -lc "source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=<configured-domain>; ros2 node list"`
5. The node list must be empty. If it is not empty, stop and ask the user to
   close the remaining ROS terminal/process. Do not proceed.
6. Run each runtime stage in a separate Windows PowerShell call.
7. Never chain runtime stages in one WSL shell.

The stage scripts also refuse to start a runtime stage if `ros2 node list`
returns any nodes on the configured domain. `in_wsl.sh` shuts down WSL before runtime
scripts when invoked from Windows Git Bash, but this automatic shutdown does
not apply when `in_wsl.sh` is invoked inside WSL. Follow the manual protocol
for every Windows PowerShell/WSL call.

Single-robot and default RV-2FR compatibility launches use unique namespaces
to avoid `/controller_manager` collisions. R/D GPIO launches use `gpio_r` and
`gpio_d` namespaces. Multi-robot launches use `rc1` and `rc2`.

Before every RT ToolBox3 runtime stage, reset/restart real-time external
control and confirm RC1 RV-4FRL-R is active on UDP 10000 and RC2 RV-7FRL-D
is active on UDP 10100. Confirm the simulator robot has no alarm/error.
