"""offline/01_build: build the workspace, count compiler warnings per package.

    _tools/in_wsl.sh build.py runs/<run>
"""
import os
import re
import sys
from collections import defaultdict
from pathlib import Path

from stagelib import REPO, Stage, git

stage = Stage(sys.argv, 'offline', '01_build')
ws = Path(stage.cfg['WS'])
link = ws / 'src' / 'melfa_ros2_driver'

linked = link.exists() and link.resolve() == REPO.resolve()
stage.result('workspace links to this repository', linked,
             str(link.resolve()) if link.exists() else
             f'missing: run  mkdir -p {ws}/src && ln -s {REPO} {link}')
if not linked:
    stage.finish()

stage.note(f'Commit built: `{git("rev-parse", "--short=8", "HEAD")}`')
colcon = ['colcon', '--log-base', str(ws / 'log'), 'build', '--base-paths', str(ws / 'src'),
          '--build-base', str(ws / 'build'), '--install-base', str(ws / 'install'),
          '--symlink-install', '--event-handlers', 'console_direct+']
rc = stage.run_cmd('colcon_build', colcon, timeout=1800)
log = stage.log_text('colcon_build')
summary = re.findall(r'^Summary: .*$', log, re.MULTILINE)
stage.result('colcon build succeeds', rc == 0, summary[-1] if summary else f'exit code {rc}')

# An incremental build prints no warnings for files it didn't recompile, so rebuild the
# zero-warning packages from clean and count their warnings from that log too.
strict = stage.acc['build']['zero_warning_packages']
rc_clean = stage.run_cmd('colcon_clean_rebuild', colcon + ['--packages-select', *strict, '--cmake-clean-first'],
                         timeout=1800)
stage.result(f'clean rebuild of {", ".join(strict)} succeeds', rc_clean == 0, f'exit code {rc_clean}')
log += '\n' + stage.log_text('colcon_clean_rebuild')

# Warnings: unique file:line:col per package (the same warning can print twice).
warnings = defaultdict(set)
pkg_re = re.compile(r'melfa_ros2_driver/(?:melfa_moveit_config/)?([A-Za-z0-9_]+)/([^:\s]+):(\d+):(\d+): warning: (.*)$')
for line in log.splitlines():
    m = pkg_re.search(line)
    if m:
        pkg, path, row, col, text = m.groups()
        warnings[pkg].add(f'{path}:{row}:{col}: {text.strip()}')
cmake_warnings = len(re.findall(r'^CMake Warning', log, re.MULTILINE))

for pkg in strict:
    count = len(warnings.get(pkg, ()))
    stage.result(f'{pkg} has no compiler warnings', count == 0, f'{count} warning(s)')

stage.note(f'CMake warnings: {cmake_warnings}')
for pkg in sorted(warnings):
    stage.note(f'\n### {pkg}: {len(warnings[pkg])} warning(s)\n')
    stage.notes.extend(f'- `{w}`' for w in sorted(warnings[pkg]))
if not warnings:
    stage.note('No compiler warnings in any package.')
stage.finish()
