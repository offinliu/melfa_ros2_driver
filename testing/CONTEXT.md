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

1. Start one with `_tools/in_wsl.sh new_run.sh offline` (or `rt-toolbox3`). It prints the run folder, `runs/<date>_<commit>_<pipeline>/`, and fills in `run.md` from [_templates/run.md](_templates/run.md).
2. Each stage writes into `runs/<run>/<stage>/`: `report.md`, `logs/`, and `check.md`.
3. `rt-toolbox3` needs an offline run of the same commit whose `01_build` passed.

Factory (every run): `_shared/environment.md`, `_shared/acceptance.yaml`, `_shared/rt-toolbox3.md`, `setup/local.env`.
Product (each run): `runs/<run>/`.

## Status

A stage is done when `runs/<run>/<stage>/check.md` starts with `pass`. A check a person has to make starts as `fail: waiting for person check (...)` until they confirm. `_tools/in_wsl.sh status.py` rebuilds `runs/_index.md` from these files; never edit the index by hand.
