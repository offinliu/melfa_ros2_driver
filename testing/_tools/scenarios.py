"""Launch a robot or a cell, run the standard checks on it, stop it. Used by mock.py and gazebo.py."""

import time

from robot_check import Checker


def run_scenario(stage, title, launch_cmd, robots, *, timeout, revolute_step, require_gpio=False,
                 extra_checks=None):
    """Launch, check every robot (controllers, joints, pose, isolated motion), then stop."""
    proc = stage.launch(title.replace(' ', '_').replace('/', '_'), launch_cmd)
    checker = Checker(robots)
    try:
        expected_base = {'joint_state_broadcaster': 'active', 'forward_position_controller': 'inactive'}
        ready = True
        for r in robots:
            expected = dict(expected_base, **{f"{r['model']}_controller": 'active'})
            if require_gpio:
                expected['gpio_controller'] = 'active'
            ok, detail = checker.controllers(r, expected, timeout)
            ready &= stage.result(f'{title}: {r["name"]} controllers', ok, detail)
        if not ready:
            return False
        acc = stage.acc
        for r in robots:
            stage.result(f'{title}: {r["name"]} joint states', *checker.joint_states(r))
            stage.result(f'{title}: {r["name"]} base pose', *checker.base_pose(
                r, acc['tf']['position_tolerance'], acc['tf']['angle_tolerance']))
        for i in range(len(robots)):
            for name, ok, detail in checker.move(i, acc['motion'], revolute_step):
                stage.result(f'{title}: {name}', ok, detail)
        if extra_checks:
            extra_checks(checker)
        if proc.poll() is not None:
            stage.result(f'{title}: launch still running', False, f'exited with {proc.returncode}')
        return True
    finally:
        checker.close()
        stage.stop(proc)
        time.sleep(2)
