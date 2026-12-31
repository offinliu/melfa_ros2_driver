"""Shared helpers for the stage scripts: run folders, checks, launches, configuration.

Every stage script does:
    stage = Stage(sys.argv, 'offline', '03_mock')
    stage.result('name', ok, 'detail') ...
    stage.finish()            # or stage.finish(person='what the person confirms')
which writes runs/<run>/<stage>/report.md and check.md (first line pass / fail: <why>).
"""

import datetime
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

TESTING = Path(__file__).resolve().parent.parent
REPO = TESTING.parent
# Overrides for trying the scripts themselves (a scratch runs folder, other thresholds).
# Stage reports record them; real runs use neither.
RUNS = Path(os.environ.get('MELFA_TEST_RUNS', TESTING / 'runs'))
ACCEPTANCE = Path(os.environ.get('MELFA_TEST_ACCEPTANCE', TESTING / '_shared' / 'acceptance.yaml'))


def config():
    """setup/local.env (or the example) as a dict; values from the environment win."""
    path = TESTING / 'setup' / 'local.env'
    if not path.exists():
        path = TESTING / 'setup' / 'local.env.example'
    values = {}
    for line in path.read_text(encoding='utf-8').splitlines():
        line = line.strip()
        if line and not line.startswith('#') and '=' in line:
            key, value = line.split('=', 1)
            values[key.strip()] = value.strip()
    for key in list(values):
        values[key] = os.environ.get(key, values[key])
    values['WS'] = os.path.expanduser(values.get('WS', '~/melfa_ws'))
    return values


def acceptance():
    with open(ACCEPTANCE, encoding='utf-8') as f:
        return yaml.safe_load(f)


def git(*args):
    cmd = ['git', '-c', 'safe.directory=*', '-c', 'core.autocrlf=true', '-C', str(REPO), *args]
    return subprocess.run(cmd, capture_output=True, text=True).stdout.strip()


def resolve_run(arg):
    run = Path(arg)
    if not run.is_absolute():
        run = RUNS / run.name
    if not run.is_dir():
        sys.exit(f'Run folder {run} not found. Start one with: _tools/in_wsl.sh new_run.py <pipeline>')
    return run


def stages_of(pipeline):
    return sorted(p.name for p in (TESTING / pipeline).iterdir() if p.is_dir() and p.name[:2].isdigit())


def verdict(path):
    if not path.exists():
        return None
    return path.read_text(encoding='utf-8').splitlines()[0].strip() if path.stat().st_size else ''


class Stage:
    def __init__(self, argv, pipeline, name):
        if len(argv) < 2:
            sys.exit(f'usage: _tools/in_wsl.sh {Path(argv[0]).name} <run folder>')
        self.run = resolve_run(argv[1])
        self.pipeline = pipeline
        self.name = name
        self.cfg = config()
        self.acc = acceptance()
        self.rows = []
        self.notes = []
        self.procs = []
        self.started = time.time()
        for var in ('MELFA_TEST_RUNS', 'MELFA_TEST_ACCEPTANCE'):
            if var in os.environ:
                self.notes.append(f'**Override:** `{var}={os.environ[var]}` (not a real run).')

        stages = stages_of(pipeline)
        index = stages.index(name)
        if index > 0:
            previous = stages[index - 1]
            v = verdict(self.run / previous / 'check.md')
            if not (v or '').startswith('pass'):
                sys.exit(f'{previous} has not passed in {self.run.name} ({v or "not run"}). '
                         f'Nothing moves on until it does.')

        self.dir = self.run / name
        self.logs = self.dir / 'logs'
        self.logs.mkdir(parents=True, exist_ok=True)
        self._write_check('fail: stage did not finish')
        domain = self.cfg['OFFLINE_DOMAIN' if pipeline == 'offline' else 'RT_DOMAIN']
        os.environ['ROS_DOMAIN_ID'] = domain
        os.environ['GZ_PARTITION'] = f'melfa_test_{domain}'  # Gazebo's own discovery, isolated too
        runtime_stages = {
            ('offline', '03_mock'),
            ('offline', '04_gazebo'),
            ('rt-toolbox3', '02_single-robot'),
            ('rt-toolbox3', '03_gpio'),
            ('rt-toolbox3', '04_multi-robot'),
        }
        if (pipeline, name) in runtime_stages:
            nodes = subprocess.run(
                ['ros2', 'node', 'list'], capture_output=True, text=True)
            if nodes.returncode != 0:
                sys.exit(f'ros2 node list failed on ROS_DOMAIN_ID={domain}: {nodes.stderr.strip()}')
            if nodes.stdout.strip():
                sys.exit(
                    f'ROS_DOMAIN_ID={domain} has stale nodes before {pipeline}/{name}: '
                    f'{nodes.stdout.strip()}. Close ROS terminals, run wsl.exe --shutdown from '
                    'Windows PowerShell, restart WSL, and rerun this stage.')
        signal.signal(signal.SIGTERM, lambda *_: (self.stop_all(), sys.exit(1)))
        print(f'== {pipeline}/{name} in {self.run.name} (ROS_DOMAIN_ID={domain})', flush=True)

    # -- results -------------------------------------------------------------
    def result(self, name, ok, detail=''):
        self.rows.append((name, bool(ok), str(detail)))
        print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)
        return ok

    def note(self, text):
        self.notes.append(text)

    def failed(self):
        return [r for r in self.rows if not r[1]]

    def _write_check(self, line):
        (self.dir / 'check.md').write_text(line + '\n', encoding='utf-8')

    def finish(self, person=None):
        self.stop_all()
        failed = self.failed()
        if failed:
            check = 'fail: ' + '; '.join(f'{n} ({d})' if d else n for n, _, d in failed)
        elif not self.rows:
            check = 'fail: no checks ran'
        elif person:
            check = f'fail: waiting for person check ({person})'
        else:
            check = 'pass'
        lines = [f'# {self.pipeline}/{self.name} - {self.run.name}', '',
                 f'- finished: {datetime.datetime.now().isoformat(timespec="seconds")}',
                 f'- duration: {time.time() - self.started:.0f} s',
                 f'- check: {check}', '',
                 '| Check | Result | Detail |', '|---|---|---|']
        for name, ok, detail in self.rows:
            lines.append(f"| {name} | {'pass' if ok else 'FAIL'} | {detail.replace('|', '/')} |")
        if person:
            lines += ['', '## Person check', '', person]
        if self.notes:
            lines += ['', '## Notes', ''] + self.notes
        lines += ['', 'Logs: `logs/`']
        (self.dir / 'report.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
        self._write_check(check)
        print(f'== check: {check}', flush=True)
        sys.exit(0 if check == 'pass' or check.startswith('fail: waiting for person') else 1)

    # -- processes -----------------------------------------------------------
    def launch(self, name, cmd):
        """Start a command in its own process group, output to logs/<name>.log."""
        log = open(self.logs / f'{name}.log', 'w', encoding='utf-8')
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.procs.append((name, proc, log))
        return proc

    def stop(self, proc, grace=6.0):
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        if proc.poll() is None:
            try:
                proc.wait(timeout=grace)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        else:
            time.sleep(0.5)
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    def stop_all(self):
        for _, proc, log in reversed(self.procs):
            self.stop(proc)
            log.close()
        self.procs = []

    def log_text(self, name):
        path = self.logs / f'{name}.log'
        return path.read_text(encoding='utf-8', errors='replace') if path.exists() else ''

    def run_cmd(self, name, cmd, timeout=600):
        """Run a command to completion, output to logs/<name>.log; returns the exit code."""
        with open(self.logs / f'{name}.log', 'w', encoding='utf-8') as log:
            try:
                return subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, timeout=timeout).returncode
            except subprocess.TimeoutExpired:
                return 124
