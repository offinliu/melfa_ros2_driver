# 02_static - expand models, validate cells

One job: check every robot description and cell file without starting any robot.

## Inputs
- Working (this run): `../../runs/{run}/01_build/check.md`
- Reference (every run): `fixtures/` (broken cell files; the first line of each says the error it must raise)
- Reference (every run): `../../../melfa_bringup/config/robot_models.yaml`
- Reference (every run): `../../../melfa_bringup/config/cells/`

Do NOT load: the URDF/xacro sources themselves, other stages, earlier runs.

## Process
1. Run `_tools/in_wsl.sh static.py runs/{run}`.
2. For each model in `robot_models.yaml` it expands the xacro four ways (mock; mock with prefix, namespace, pose and tool; real hardware; Gazebo), runs `check_urdf`, and checks joints, base pose, tool, GPIO count and plugins.
3. Every shipped cell file must load; every file in `fixtures/` must be rejected with its expected message.
4. A new failure mode for cell files gets a new `fixtures/bad_<case>.yaml`, first line `# expect: <message part>`.

## Outputs
- `report.md`, `check.md`, `logs/*.urdf` -> `runs/{run}/02_static/`

## Check
`static.py` writes `check.md`: pass when every expansion, every shipped cell and every fixture behaves as expected.
