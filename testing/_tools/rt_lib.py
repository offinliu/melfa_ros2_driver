"""Helpers for the rt-toolbox3 stages: simulator address, safety gate, driver launch, GPIO calls."""

import subprocess
import time

from melfa_msgs.msg import GpioState
from melfa_msgs.srv import GpioConfigure, ModeConfigure

from stagelib import RUNS, git, verdict


def windows_host():
    """The Windows host as seen from WSL with NAT networking: the default gateway."""
    out = subprocess.run(['ip', 'route'], capture_output=True, text=True).stdout
    for line in out.splitlines():
        if line.startswith('default via '):
            return line.split()[2]
    return ''


def simulator_address(cfg):
    """(host, [ports], problem). problem is '' when the address is allowed."""
    gateway = windows_host()
    host = gateway if cfg.get('RT_HOST', 'auto') in ('', 'auto') else cfg['RT_HOST']
    try:
        ports = [int(p) for p in cfg.get('RT_PORTS', '10000').split(',') if p.strip()]
    except ValueError:
        return host, [], f"RT_PORTS '{cfg.get('RT_PORTS')}' is not a comma separated list of ports"
    if not host:
        return host, ports, 'no default gateway in WSL; is networkingMode NAT?'
    if host != gateway and cfg.get('RT_HOST_IS_SIMULATOR', 'false').lower() != 'true':
        return host, ports, (f'RT_HOST {host} is not the Windows host ({gateway}). These stages move the '
                             'robot; set RT_HOST_IS_SIMULATOR=true only for a simulator on another PC')
    if len(set(ports)) != len(ports):
        return host, ports, 'RT_PORTS has duplicates; each simulator instance needs its own port'
    return host, ports, ''


def offline_build_passed():
    """True if an offline run of the current commit has 01_build passing."""
    commit = git('rev-parse', '--short=8', 'HEAD')
    for run in RUNS.glob(f'*_{commit}_offline'):
        if (verdict(run / '01_build' / 'check.md') or '').startswith('pass'):
            return True, run.name
    return False, commit


def driver_launch(cfg, host, port, extra=()):
    return ['ros2', 'launch', 'melfa_bringup', 'melfa_control.launch.py',
            f"robot_model:={cfg['RT_MODEL']}", 'use_fake_hardware:=false',
            f'robot_ip:={host}', f'robot_port:={port}',
            f"controller_type:={cfg['RT_CONTROLLER_TYPE']}",
            f"controller_config:={cfg.get('RT_IO_CONFIG', 'custom_io_params.yaml')}",
            'packet_lost_log:=0', 'start_rviz:=false', *extra]


def packet_lost_count(log_text):
    return log_text.count('Packet lost')


class Gpio:
    """configure_mode / configure_gpio / one IO state topic of a gpio_controller."""

    def __init__(self, node, namespace='', interface='hand'):
        base = f'/{namespace}/gpio_controller' if namespace else '/gpio_controller'
        self.node = node
        self.mode = node.create_client(ModeConfigure, f'{base}/configure_mode')
        self.config = node.create_client(GpioConfigure, f'{base}/configure_gpio')
        self.state = None
        stem = interface[:-3] if interface.endswith('_io') else interface
        topic = f'{base}/{stem}_io_state'
        node.create_subscription(GpioState, topic, self._state, 10)

    def _state(self, msg):
        self.state = msg

    def _call(self, client, request, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(request)
        end = time.time() + timeout
        while not future.done() and time.time() < end:
            time.sleep(0.05)
        return future.result() if future.done() else None

    def enable_all(self):
        req = ModeConfigure.Request()
        for field in ('hand_io_interface', 'plc_link_io_interface', 'safety_io_interface',
                      'io_unit_interface', 'misc1_io_interface', 'misc2_io_interface', 'misc3_io_interface'):
            setattr(req, field, True)
        res = self._call(self.mode, req)
        return bool(res and res.success)

    def write(self, bitid, data, mask=0xFF):
        req = GpioConfigure.Request(bitid=bitid, mode=GpioConfigure.Request.SET_WRITE_OUT,
                                    bitdata=data, bitmask=mask)
        res = self._call(self.config, req)
        return bool(res and res.success)

    def read_out(self, bitid, settle=0.175):
        """Select bitid for READ_OUT and return the interface output_data seen afterwards."""
        req = GpioConfigure.Request(bitid=bitid, mode=GpioConfigure.Request.SET_READ_OUT, bitdata=0, bitmask=0)
        res = self._call(self.config, req)
        if not (res and res.success):
            return None
        self.state = None
        time.sleep(settle)
        return self.state.output_data if self.state is not None else None
