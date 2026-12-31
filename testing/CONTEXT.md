# MELFA test workspace - the two pipelines

The flow: build the commit, check what can be checked without running, run it on mock hardware and in Gazebo, then against the RT ToolBox3 simulator.

| Pipeline | Stage | Job |
|---|---|---|
| offline | `01_build` | build everything, count warnings |
| offline | `02_static` | expand every model, validate cell files |
| offline | `03_mock` | run robots and cells on mock hardware |
| offline | `04_gazebo` | run robots and a cell in Gazebo |
| rt-toolbox3 | `01_preflight` | confirm simulator is reachable and safe |
| rt-toolbox3 | `02_single-robot` | real driver moves one simulated robot |
| rt-toolbox3 | `03_gpio` | write and read GPIOs |
| rt-toolbox3 | `04_multi-robot` | two simulators, isolated robots and GPIOs |

Each stage's own `CONTEXT.md` holds its inputs, process, outputs and check.

## A run

1. Start one with `_tools/in_wsl.sh new_run.py offline` (or `rt-toolbox3`). It prints the run folder, `runs/<date-time>_<commit>_<pipeline>/`, and fills in `run.md` from [_templates/run.md](_templates/run.md).
2. Each stage writes into `runs/<run>/<stage>/`: `report.md`, `logs/`, and `check.md`.
3. `rt-toolbox3` needs any offline run of the same commit whose `01_build`
   passed. Preflight scans all offline runs and accepts the first matching
   passing run; it does not require the newest run.

Factory (every run): `_shared/environment.md`, `_shared/acceptance.yaml`, `_shared/rt-toolbox3.md`, `setup/local.env`.
Product (each run): `runs/<run>/`.

## Status

A stage is done when `runs/<run>/<stage>/check.md` starts with `pass`. A
mandatory person check starts as `fail: waiting for person check (...)`
until confirmed. Optional person checks do not block an automated `pass`;
use `confirm.py ... --optional` to record a positive/negative optional
verdict. `_tools/in_wsl.sh status.py` rebuilds `runs/_index.md` from these
files; never edit the index by hand.

## Shared-domain runtime rule

Offline runtime stages use `OFFLINE_DOMAIN`; RT ToolBox3 runtime stages use
`RT_DOMAIN`. Both values come from `setup/local.env`.
Before every runtime stage, close ROS/robot terminals, run `wsl.exe --shutdown`
from Windows PowerShell, restart WSL, verify `ros2 node list` is empty on
the configured domain, and run the stage in a separate Windows PowerShell call.
Never chain runtime stages in one WSL shell.
