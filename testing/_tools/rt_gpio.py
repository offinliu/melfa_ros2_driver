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

controller_configs = [
    ('R', cfg['RT_MODEL'], cfg['RT_CONTROLLER_TYPE'], ports[0]),
    ('D', cfg['RT_MODEL_2'], cfg['RT_CONTROLLER_TYPE_2'], ports[1]),
]
for controller_type, model, configured_type, port in controller_configs:
    namespace = f'gpio_{controller_type.lower()}'
    r = robot(model, namespace=namespace, name=controller_type)
    type_cfg = dict(cfg)
    type_cfg['RT_MODEL'] = model
    type_cfg['RT_CONTROLLER_TYPE'] = configured_type
    proc = stage.launch(
        f'driver_{controller_type}',
        driver_launch(type_cfg, host, port, extra=(f'namespace:=/{namespace}',)))
    checker = Checker([r])
    try:
        ok, detail = checker.controllers(
            r, {'gpio_controller': 'active'}, stage.acc['controllers']['startup_timeout'])
        if stage.result(f'{controller_type} gpio_controller active', ok, detail):
            gpio = Gpio(checker.node, namespace=namespace)
            stage.result(f'{controller_type} configure_mode enables every IO interface', gpio.enable_all())
            pattern = acc['gpio_test_pattern']
            for interface, bitid in acc['gpio_test_bitids'][controller_type].items():
                if interface == 'io_unit_io':
                    continue
                interface_gpio = Gpio(checker.node, namespace=namespace, interface=interface)
                for value in (pattern, (~pattern) & 0xFF, 0):
                    written = interface_gpio.write(bitid, value)
                    time.sleep(1.0)
                    read = interface_gpio.read_out(bitid)
                    stage.result(
                        f'{controller_type} {interface} outputs {bitid}.. written 0x{value:02X} '
                        'and read back',
                        written and read is not None and (read & 0xFF) == value,
                        f'write {"ok" if written else "refused"}, read '
                        f'{"nothing" if read is None else hex(read & 0xFF)}')
    finally:
        checker.close()
        stage.stop(proc)

stage.finish()
