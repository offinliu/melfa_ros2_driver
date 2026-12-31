"""rt-toolbox3/03_gpio: enable all IO interfaces, write and read back the hand outputs.

    _tools/in_wsl.sh rt_gpio.py runs/<run>
"""
import sys
import time

from robot_check import Checker, robot
from rt_lib import Gpio, driver_launch, simulator_address
from stagelib import Stage

stage = Stage(sys.argv, 'rt-toolbox3', '03_gpio')
cfg = stage.cfg
acc = stage.acc['rt_toolbox3']
host, ports, problem = simulator_address(cfg)
if problem:
    stage.result('simulator address', False, problem)
    stage.finish()

r = robot(cfg['RT_MODEL'])
proc = stage.launch('driver', driver_launch(cfg, host, ports[0]))
checker = Checker([r])
try:
    ok, detail = checker.controllers(r, {'gpio_controller': 'active'}, stage.acc['controllers']['startup_timeout'])
    if stage.result('gpio_controller active', ok, detail):
        gpio = Gpio(checker.node)
        stage.result('configure_mode enables every IO interface', gpio.enable_all())
        bitid, pattern = acc['gpio_test_bitid'], acc['gpio_test_pattern']
        for value in (pattern, (~pattern) & 0xFF, 0):
            written = gpio.write(bitid, value)
            time.sleep(1.0)
            read = gpio.read_out(bitid)
            stage.result(f'hand outputs {bitid}.. written 0x{value:02X} and read back',
                         written and read is not None and (read & 0xFF) == value,
                         f'write {"ok" if written else "refused"}, read '
                         f'{"nothing" if read is None else hex(read & 0xFF)}')
finally:
    checker.close()
    stage.stop(proc)

pattern = acc['gpio_test_pattern']
stage.finish(person=(f"In the RT ToolBox3 IO monitor, outputs {acc['gpio_test_bitid']}-{acc['gpio_test_bitid'] + 7} "
                     f"showed 0x{pattern:02X}, then 0x{(~pattern) & 0xFF:02X}, then all off."))
