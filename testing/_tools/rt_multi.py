"""rt-toolbox3/04_multi-robot: two simulator instances, one cell; motion and GPIOs stay per robot.

    _tools/in_wsl.sh rt_multi.py runs/<run>
"""
import sys
import time

import yaml

from robot_check import robots_from_cell
from rt_lib import Gpio, simulator_address
from scenarios import run_scenario
from stagelib import Stage

stage = Stage(sys.argv, 'rt-toolbox3', '04_multi-robot')
cfg = stage.cfg
acc = stage.acc['rt_toolbox3']
host, ports, problem = simulator_address(cfg)
if problem or len(ports) < 2:
    stage.result('two simulator instances configured', False,
                 problem or f'RT_PORTS has {len(ports)} port(s); this stage needs two RT ToolBox3 instances')
    stage.finish()

models = [cfg['RT_MODEL'], cfg.get('RT_MODEL_2') or cfg['RT_MODEL']]
cell = {'cell': {'world_frame': 'world'}, 'robots': [
    {'name': f'rc{i + 1}', 'model': models[i], 'pose': {'xyz': [1.2 * i, 0.0, 0.0], 'rpy': [0.0, 0.0, 0.0]},
     'hardware': {'type': 'real', 'ip': host, 'port': ports[i], 'controller_type': cfg['RT_CONTROLLER_TYPE'],
                  'packet_lost_log': 1},
     'io_config': cfg.get('RT_IO_CONFIG', 'custom_io_params.yaml')} for i in range(2)]}
cell_file = stage.dir / 'rt_cell.yaml'
cell_file.write_text(yaml.safe_dump(cell, sort_keys=False), encoding='utf-8')
robots, _ = robots_from_cell(str(cell_file))


def gpio_isolation(checker):
    gpios = [Gpio(checker.node, r['namespace']) for r in robots]
    bitid, pattern = acc['gpio_test_bitid'], acc['gpio_test_pattern']
    for g in gpios:
        g.enable_all()
    for i, g in enumerate(gpios):
        other = gpios[1 - i]
        before = other.read_out(bitid)
        written = g.write(bitid, pattern)
        time.sleep(1.0)
        own = g.read_out(bitid)
        after = other.read_out(bitid)
        stage.result(f"{robots[i]['name']} GPIO write reaches only {robots[i]['name']}",
                     written and own is not None and (own & 0xFF) == pattern and after == before,
                     f'own {own}, other before {before} after {after}')
        g.write(bitid, 0)


run_scenario(stage, 'two simulators', ['ros2', 'launch', 'melfa_bringup', 'melfa_cell.launch.py',
                                       f'cell:={cell_file}', 'start_rviz:=false'],
             robots, timeout=stage.acc['controllers']['startup_timeout'],
             revolute_step=stage.acc['motion']['simulator_revolute_step'], require_gpio=True,
             extra_checks=gpio_isolation)
stage.finish(person=('Each RT ToolBox3 instance showed only its own robot moving, one after the other, and '
                     f"its own outputs {acc['gpio_test_bitid']}.. changing in its IO monitor."))
