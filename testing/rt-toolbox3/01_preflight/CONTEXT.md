# 01_preflight - simulator reachable and safe

One job: confirm the RT ToolBox3 simulator is set up, reachable from WSL, and the only thing these stages will drive.

## Inputs
- Working (this run): `../../runs/{run}/run.md`
- Reference (every run): `../../_shared/rt-toolbox3.md`
- Reference (every run): `../../setup/questionnaire.md` (what the machine's local.env must contain)

Do NOT load: offline stage folders (the script finds the offline build verdict), driver sources.

## Process
Before this stage, reset/restart real-time external control and confirm RC1
RV-4FRL-R is active on UDP 10000 and RC2 RV-7FRL-D is active on UDP 10100.
Confirm both simulator robots have no alarm/error.

1. If there is no run folder yet, start one: run `_tools/in_wsl.sh new_run.py rt-toolbox3`.
2. Run `_tools/in_wsl.sh rt_preflight.py runs/{run}`. It requires an offline run
   of the same commit whose `01_build` passed, `RT_ENABLED=true`, a simulator
   address that is the Windows host (unless `RT_HOST_IS_SIMULATOR=true`), and
   valid model/controller types. It notes ping and Windows Firewall findings.
   The script scans all offline runs for the current commit and accepts any
   run whose `01_build/check.md` starts with `pass`. It does not require the
   newest offline run. The report says which existing run supplied the build
   pass. A new offline run with a passing build is also accepted, but it does
   not replace an older passing run in the report.
3. If the scripted checks pass, ask the person the question in the report's "Person check" section. Record the answer with `_tools/in_wsl.sh confirm.py runs/{run} 01_preflight "<what they confirmed>"`, or `--reject "<why>"`.

## Outputs
- `report.md`, `check.md` -> `runs/{run}/01_preflight/`

## Check
A person confirms RT ToolBox3 is running the configured project with real-time external control on the configured port(s). Until then `check.md` reads `fail: waiting for person check (...)`.
