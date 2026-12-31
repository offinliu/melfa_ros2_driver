# 01_preflight - simulator reachable and safe

One job: confirm the RT ToolBox3 simulator is set up, reachable from WSL, and the only thing these stages will drive.

## Inputs
- Working (this run): `../../runs/{run}/run.md`
- Reference (every run): `../../_shared/rt-toolbox3.md`
- Reference (every run): `../../setup/questionnaire.md` (what the machine's local.env must contain)

Do NOT load: offline stage folders (the script finds the offline build verdict), driver sources.

## Process
1. If there is no run folder yet, start one: run `_tools/in_wsl.sh new_run.py rt-toolbox3`.
2. Run `_tools/in_wsl.sh rt_preflight.py runs/{run}`. It requires an offline run of the same commit whose `01_build` passed, `RT_ENABLED=true`, a simulator address that is the Windows host (unless `RT_HOST_IS_SIMULATOR=true`), and a valid model and controller type. It notes ping and Windows Firewall findings.
3. If the scripted checks pass, ask the person the question in the report's "Person check" section. Record the answer with `_tools/in_wsl.sh confirm.py runs/{run} 01_preflight "<what they confirmed>"`, or `--reject "<why>"`.

## Outputs
- `report.md`, `check.md` -> `runs/{run}/01_preflight/`

## Check
A person confirms RT ToolBox3 is running the configured project with real-time external control on the configured port(s). Until then `check.md` reads `fail: waiting for person check (...)`.
