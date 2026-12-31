"""offline/04_gazebo: one robot, then a two-robot cell, in headless Gazebo.

    _tools/in_wsl.sh gazebo.py runs/<run>
"""
import subprocess
import sys

from robot_check import robot, robots_from_cell
from scenarios import run_scenario
from stagelib import Stage

stage = Stage(sys.argv, 'offline', '04_gazebo')
timeout = stage.acc['controllers']['gazebo_startup_timeout']
step = stage.acc['motion']['revolute_step']
gz_args = 'gz_args:=-r -s -v 2 empty.sdf'


def models_in_world(names):
    def check(_checker):
        out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True, timeout=20).stdout
        missing = [n for n in names if f'- {n}' not in out]
        stage.result(f'gazebo world has {", ".join(names)}', not missing, f'missing {missing}' if missing else '')
    return check


run_scenario(stage, 'rv4fr in gazebo',
             ['ros2', 'launch', 'melfa_bringup', 'rv4fr_control.launch.py', 'use_sim:=true',
              'namespace:=gazebo_rv4fr', 'start_rviz:=false', gz_args],
             [robot('rv4fr', 'gazebo_rv4fr')], timeout=timeout, revolute_step=step,
             extra_checks=models_in_world(['rv4fr']))

robots, _ = robots_from_cell('two_robots_sim.yaml')
run_scenario(stage, 'cell two_robots_sim.yaml',
             ['ros2', 'launch', 'melfa_bringup', 'melfa_cell.launch.py', 'cell:=two_robots_sim.yaml',
              'start_rviz:=false', gz_args],
             robots, timeout=timeout, revolute_step=step,
             extra_checks=models_in_world([r['namespace'] for r in robots]))
stage.finish()
