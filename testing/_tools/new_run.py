"""Start a run: copy _templates/run.md into runs/<date-time>_<commit>_<pipeline>/ and print its path.

    _tools/in_wsl.sh new_run.py offline|rt-toolbox3
"""
import datetime
import sys

from stagelib import RUNS, TESTING, config, git

PIPELINES = ('offline', 'rt-toolbox3')

if len(sys.argv) != 2 or sys.argv[1] not in PIPELINES:
    sys.exit(f'usage: _tools/in_wsl.sh new_run.py {"|".join(PIPELINES)}')
pipeline = sys.argv[1]
cfg = config()

commit = git('rev-parse', '--short=8', 'HEAD') or 'unknown'
branch = git('rev-parse', '--abbrev-ref', 'HEAD') or 'unknown'
dirty = git('status', '--porcelain', '--untracked-files=no')
dirty_count = len([line for line in dirty.splitlines() if line.strip()])
now = datetime.datetime.now()
run_id = f"{now:%Y%m%d-%H%M%S}_{commit}_{pipeline}"

run = RUNS / run_id
run.mkdir(parents=True)
template = (TESTING / '_templates' / 'run.md').read_text(encoding='utf-8')
values = {
    'run_id': run_id, 'pipeline': pipeline, 'commit': commit, 'branch': branch,
    'dirty': f'{dirty_count} tracked file(s) modified' if dirty_count else 'none',
    'started': now.isoformat(timespec='seconds'),
    'domain': cfg['OFFLINE_DOMAIN' if pipeline == 'offline' else 'RT_DOMAIN'],
}
for key, value in values.items():
    template = template.replace('{' + key + '}', value)
(run / 'run.md').write_text(template, encoding='utf-8')
print(f'runs/{run_id}')
