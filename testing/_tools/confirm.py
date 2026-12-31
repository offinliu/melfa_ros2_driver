"""Record a person's confirmation for a stage whose scripted checks passed.

    _tools/in_wsl.sh confirm.py runs/<run> <stage> "<what the person saw>"
    _tools/in_wsl.sh confirm.py runs/<run> <stage> --reject "<what was wrong>"

Only turns 'fail: waiting for person check (...)' into pass; any other verdict is left alone.
"""
import datetime
import sys

from stagelib import resolve_run, verdict

if len(sys.argv) < 4:
    sys.exit(__doc__)
run, stage_name = resolve_run(sys.argv[1]), sys.argv[2]
reject = sys.argv[3] == '--reject'
text = ' '.join(sys.argv[4:] if reject else sys.argv[3:]).strip()
check = run / stage_name / 'check.md'
current = verdict(check)
if current is None or not current.startswith('fail: waiting for person check'):
    sys.exit(f'{stage_name} is not waiting for a person check (check.md: {current or "missing"}).')
stamp = datetime.datetime.now().isoformat(timespec='seconds')
line = f'fail: person rejected: {text}' if reject else f'pass (person confirmed {stamp}: {text})'
check.write_text(line + '\n', encoding='utf-8')
with open(run / stage_name / 'report.md', 'a', encoding='utf-8') as f:
    f.write(f'\n## Person verdict\n\n{line}\n')
print(line)
