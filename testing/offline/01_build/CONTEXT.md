# 01_build - build and count warnings

One job: build the whole workspace from this checkout and count compiler warnings per package.

## Inputs
- Working (this run): `../../runs/{run}/run.md`
- Reference (every run): `../../_shared/environment.md`
- Reference (every run): `../../_shared/acceptance.yaml` (`build`)

Do NOT load: other stages' folders, earlier runs, the package sources (the script reads the build log).

## Process
1. If there is no run folder yet, start one: run `_tools/in_wsl.sh new_run.py offline`.
2. Run `_tools/in_wsl.sh build.py runs/{run}`. It checks that the workspace links to this repository, builds with colcon, then rebuilds the zero-warning packages from clean (an incremental build would hide their warnings) and parses both logs.
3. If the link is wrong, the report prints the `ln -s` command; ask before running it, it replaces what the workspace builds.

## Outputs
- `report.md`, `check.md`, `logs/colcon_build.log` -> `runs/{run}/01_build/`

## Check
`build.py` writes `check.md`: pass when the build succeeds and every package in `build.zero_warning_packages` has no compiler warnings. Warnings in other packages are listed in the report, not failed.
