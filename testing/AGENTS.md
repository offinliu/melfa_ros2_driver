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
