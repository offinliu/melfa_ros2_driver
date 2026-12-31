# 03_gpio - write and read GPIOs

One job: enable every IO interface, then write a pattern to the hand outputs and read it back.

## Inputs
- Working (this run): `../../runs/{run}/02_single-robot/check.md`
- Reference (every run): `../../_shared/acceptance.yaml` (`rt_toolbox3.gpio_test_bitid`, `gpio_test_pattern`)
- Reference (every run): `../../../doc/melfa_ros2_driver.md` (section on I/O operations, for what the services do)

Do NOT load: the IO controller sources, other stages, earlier runs.

## Process
1. Run `_tools/in_wsl.sh rt_gpio.py runs/{run}`. It calls `configure_mode` with every interface enabled, then writes the pattern, its inverse and 0 to the hand outputs with `configure_gpio`, reading each back through `hand_io_state`.
2. If the scripted checks pass, ask the person the report's "Person check" question and record it with `_tools/in_wsl.sh confirm.py runs/{run} 03_gpio "<what they saw>"` (or `--reject`).

## Outputs
- `report.md`, `check.md`, `logs/` -> `runs/{run}/03_gpio/`

## Check
A person confirms the RT ToolBox3 IO monitor showed the pattern, its inverse, then all outputs off.
