# 03_gpio - write and read GPIOs

One job: enable every IO interface, then write a pattern to the hand outputs and read it back.

## Inputs
- Working (this run): `../../runs/{run}/02_single-robot/check.md`
- Reference (every run): `../../_shared/acceptance.yaml` (`rt_toolbox3.gpio_test_bitid`, `gpio_test_pattern`)
- Reference (every run): `../../../doc/melfa_ros2_driver.md` (section on I/O operations, for what the services do)

Do NOT load: the IO controller sources, other stages, earlier runs.

## Process
Before this runtime stage, close all ROS/robot terminals, run `wsl.exe --shutdown`
from Windows PowerShell, restart WSL, verify `ros2 node list` is empty on
ROS_DOMAIN_ID=22, reset/restart real-time external control, and run this stage
in a separate Windows PowerShell call.

1. Run `_tools/in_wsl.sh rt_gpio.py runs/{run}`. It calls `configure_mode` with every interface enabled, then for controller types R and D writes the pattern, its inverse and 0 to one output of hand, PLC link, misc1, misc2 and misc3 with `configure_gpio`, reading each back through its interface state topic. IO unit is skipped.
2. If the scripted checks pass, `check.md` reads `pass`. The RT ToolBox3 IO monitor
   visual check is optional because automated `configure_gpio`/`hand_io_state`
   readback is the pass/fail criterion.
3. If the person chooses to perform the visual check, ask them whether outputs
   900-907 showed 0xAA, then 0x55, then all off. Record a positive optional
   confirmation with `_tools/in_wsl.sh confirm.py runs/{run} 03_gpio --optional
   "<what they saw>"`. A negative optional result is not a scripted failure;
   record it with `--optional --reject "<what was wrong>"`.

## Outputs
- `report.md`, `check.md`, `logs/` -> `runs/{run}/03_gpio/`

## Check
Automated `configure_gpio`/state-topic readback passes for R and D. A person
visual check is optional; a positive confirmation is recorded without changing
the automated `pass` verdict.
