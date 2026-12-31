"""offline/03_mock: single robots and cells on mock hardware; the two-robot GPIO launch test.

    _tools/in_wsl.sh mock.py runs/<run>
"""
import sys

from robot_check import robot, robots_from_cell
from scenarios import run_scenario
from stagelib import REPO, Stage

stage = Stage(sys.argv, 'offline', '03_mock')
timeout = stage.acc['controllers']['startup_timeout']
step = stage.acc['motion']['revolute_step']
launch = ['ros2', 'launch', 'melfa_bringup']

# 1. The old per-model compatibility launch, with a unique namespace.
run_scenario(stage, 'rv2fr default',
             launch + ['rv2fr_control.launch.py', 'namespace:=rv2fr_default', 'start_rviz:=false'],
             [robot('rv2fr', 'rv2fr_default')], timeout=timeout, revolute_step=step)

# 2. One robot with namespace, prefix and pose.
run_scenario(stage, 'rv4fr namespaced',
             launch + ['melfa_control.launch.py', 'robot_model:=rv4fr', 'namespace:=rc1', 'prefix:=rc1_',
                       'x:=1.0', 'yaw:=1.5708', 'start_rviz:=false'],
             [robot('rv4fr', 'rc1', 'rc1_', xyz=(1.0, 0, 0), rpy=(0, 0, 1.5708))],
             timeout=timeout, revolute_step=step)

# 3. The example cells: different models, and two of the same model.
for cell in ('two_different_models.yaml', 'two_same_models.yaml'):
    robots, _ = robots_from_cell(cell)
    run_scenario(stage, f'cell {cell}', launch + ['melfa_cell.launch.py', f'cell:={cell}', 'start_rviz:=false'],
                 robots, timeout=timeout, revolute_step=step)

# 4. Each robot's own GPIO set, on mock GPIOs (melfa_io_controllers launch test).
tests = [p for p in (REPO / 'melfa_io_controllers' / 'test').glob('test_*.py')
         if 'launch_testing' in p.read_text(encoding='utf-8', errors='replace')] \
    if (REPO / 'melfa_io_controllers' / 'test').is_dir() else []
if not tests:
    stage.result('two-robot GPIO launch test', False,
                 'melfa_io_controllers/test has no launch test (the Phase 2 branch is not merged)')
else:
    ws = stage.cfg['WS']
    linters = 'copyright|cppcheck|cpplint|flake8|lint_cmake|pep257|uncrustify|xmllint'
    rc = stage.run_cmd('gpio_launch_test', [
        'colcon', '--log-base', f'{ws}/log', 'test', '--base-paths', f'{ws}/src',
        '--build-base', f'{ws}/build', '--install-base', f'{ws}/install',
        '--packages-select', 'melfa_io_controllers', '--ctest-args', '-E', linters], timeout=900)
    rc2 = stage.run_cmd('gpio_launch_test_result', [
        'colcon', 'test-result', '--test-result-base', f'{ws}/build/melfa_io_controllers', '--verbose'])
    summary = [line for line in stage.log_text('gpio_launch_test_result').splitlines() if 'Summary' in line]
    stage.result('two-robot GPIO launch test', rc == 0 and rc2 == 0,
                 summary[-1] if summary else f'colcon test exit {rc}, test-result exit {rc2}')
stage.finish()
