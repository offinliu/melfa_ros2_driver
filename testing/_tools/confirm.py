"""Record a person's confirmation for a stage whose scripted checks passed.

    _tools/in_wsl.sh confirm.py runs/<run> <stage> "<what the person saw>"
    _tools/in_wsl.sh confirm.py runs/<run> <stage> --reject "<what was wrong>"
    _tools/in_wsl.sh confirm.py runs/<run> <stage> --optional "<what the person saw>"
    _tools/in_wsl.sh confirm.py runs/<run> <stage> --optional --reject "<what was wrong>"

Turns 'fail: waiting for person check (...)' into pass. With --optional, a
current automated pass can also receive a person verdict without changing the
pass verdict.
"""
import datetime
import sys

from stagelib import resolve_run, verdict

if len(sys.argv) < 4:
    sys.exit(__doc__)
run, stage_name = resolve_run(sys.argv[1]), sys.argv[2]
args = sys.argv[3:]
optional = bool(args and args[0] == '--optional')
if optional:
    args = args[1:]
reject = bool(args and args[0] == '--reject')
if reject:
    args = args[1:]
text = ' '.join(args).strip()
check = run / stage_name / 'check.md'
current = verdict(check)
waiting = current is not None and current.startswith('fail: waiting for person check')
automated_pass = current is not None and current.startswith('pass')
if not waiting and not (optional and automated_pass):
    sys.exit(f'{stage_name} is not waiting for a person check (check.md: {current or "missing"}).')
stamp = datetime.datetime.now().isoformat(timespec='seconds')
if optional and automated_pass:
    line = (f'pass (person rejected optional {stamp}: {text})' if reject else
            f'pass (person confirmed optional {stamp}: {text})')
else:
    line = f'fail: person rejected: {text}' if reject else f'pass (person confirmed {stamp}: {text})'
check.write_text(line + '\n', encoding='utf-8')
with open(run / stage_name / 'report.md', 'a', encoding='utf-8') as f:
    f.write(f'\n## Person verdict\n\n{line}\n')
print(line)
