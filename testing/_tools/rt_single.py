"""rt-toolbox3/02_single-robot: the real driver connects to the simulator and moves one robot.

    _tools/in_wsl.sh rt_single.py runs/<run>
"""
import sys

from robot_check import robot
from rt_lib import driver_launch, packet_lost_count, simulator_address
from scenarios import run_scenario
from stagelib import Stage

stage = Stage(sys.argv, 'rt-toolbox3', '02_single-robot')
cfg = stage.cfg
host, ports, problem = simulator_address(cfg)
if problem:
    stage.result('simulator address', False, problem)
    stage.finish()

title = f"{cfg['RT_MODEL']} on RT ToolBox3"
namespace = 'rt_single'
r = robot(cfg['RT_MODEL'], namespace=namespace, name='rt_single')
run_scenario(stage, title, driver_launch(cfg, host, ports[0], extra=(f'namespace:=/{namespace}',)), [r],
             timeout=stage.acc['controllers']['startup_timeout'],
             revolute_step=stage.acc['motion']['simulator_revolute_step'], require_gpio=True)

log = stage.log_text(title.replace(' ', '_'))
stage.result('driver connected (System successfully started!)', 'System successfully started!' in log,
             '' if 'System successfully started!' in log else 'see logs: activation or connection failed')
lost = packet_lost_count(log)
limit = stage.acc['rt_toolbox3']['max_packet_lost_warnings']
stage.result('packet-lost warnings within limit', lost <= limit, f'{lost} (limit {limit})')
stage.finish(person=f"In RT ToolBox3, the simulated {cfg['RT_MODEL']} moved every joint by a small step and "
                    'back, with no alarm on the simulated controller.')
