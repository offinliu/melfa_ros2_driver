"""offline/02_static: expand every model's xacro in four variants; validate cell files.

    _tools/in_wsl.sh static.py runs/<run>
"""
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from melfa_bringup.robot_config import ConfigError, get_model, load_cell, load_models

from stagelib import TESTING, Stage

stage = Stage(sys.argv, 'offline', '02_static')
desc = Path(get_package_share_directory('melfa_description'))
bringup = Path(get_package_share_directory('melfa_bringup'))
tool = desc / 'urdf' / 'tools' / 'example_gripper.xacro'


def expand(model, args):
    info = get_model(model)
    cmd = ['xacro', str(desc / 'urdf' / info['description_file']),
           f"initial_positions_file:={desc / 'config' / info['initial_positions_file']}",
           f"controller_config:={desc / 'config' / 'custom_io_params.yaml'}", *args]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        return None, (proc.stderr.strip().splitlines() or ['xacro failed'])[-1]
    return proc.stdout, ''


def check_urdf(urdf_text, name):
    path = stage.logs / f'{name}.urdf'
    path.write_text(urdf_text, encoding='utf-8')
    proc = subprocess.run(['check_urdf', str(path)], capture_output=True, text=True)
    return proc.returncode == 0 and 'Successfully Parsed' in proc.stdout


VARIANTS = {
    'mock': [],
    'mock+prefix+pose+tool': ['prefix:=rc1_', 'namespace:=rc1', 'x:=1.0', 'yaw:=1.5708', f'tool:={tool}'],
    'real': ['use_fake_hardware:=false', 'prefix:=rc2_'],
    'sim': ['use_sim:=true', 'use_fake_hardware:=true', 'namespace:=rc1', 'prefix:=rc1_',
            'simulation_controllers:=/tmp/melfa_static_controllers.yaml'],
}

for model in sorted(load_models()):
    info = get_model(model)
    for variant, extra in VARIANTS.items():
        args = list(extra)
        if variant == 'real':
            args.append(f"controller_type:={info['default_controller_type']}")
        name = f'{model} [{variant}]'
        text, error = expand(model, args)
        if text is None:
            stage.result(name, False, error)
            continue
        root = ET.fromstring(text)
        prefix = 'rc1_' if 'prefix:=rc1_' in args else 'rc2_' if 'prefix:=rc2_' in args else ''
        joints = {j.get('name') for j in root.iter('joint')}
        gpios = [g.get('name') for g in root.iter('gpio')]
        plugins = [p.text.strip() for p in root.iter('plugin') if p.text and p.text.strip()]
        problems = []
        if not check_urdf(text, f'{model}_{variant.replace("+", "_")}'):
            problems.append('check_urdf failed')
        missing = [prefix + j for j in info['joints'] if prefix + j not in joints]
        if missing:
            problems.append(f'missing joints {missing}')
        if f'{prefix}{model}_world_to_base' not in joints:
            problems.append('base joint not prefixed')
        if variant == 'real':
            if len(gpios) != 9 or not all(g.startswith(prefix) for g in gpios):
                problems.append(f'expected 9 GPIOs named {prefix}*, got {gpios}')
            if 'melfa_driver/MELFAPositionHardwareInterface' not in plugins:
                problems.append('MELFA hardware plugin missing')
        else:
            if gpios:
                problems.append(f'unexpected GPIOs {gpios}')
        if variant == 'sim':
            if 'gz_ros2_control/GazeboSimSystem' not in plugins:
                problems.append('GazeboSimSystem plugin missing')
            if [n.text for n in root.iter('namespace')] != ['/rc1']:
                problems.append('gz_ros2_control namespace missing')
        if variant == 'mock+prefix+pose+tool':
            base = next(j for j in root.iter('joint') if j.get('name') == f'{prefix}{model}_world_to_base')
            origin = base.find('origin')
            xyz = [float(v) for v in origin.get('xyz').split()]
            rpy = [float(v) for v in origin.get('rpy').split()]
            if xyz != [1.0, 0.0, 0.0] or abs(rpy[2] - 1.5708) > 1e-9:
                problems.append(f'base pose {xyz} {rpy}')
            if f'{prefix}tool_tcp' not in {link.get('name') for link in root.iter('link')}:
                problems.append('tool not attached')
        stage.result(name, not problems, '; '.join(problems) or f'{len(joints)} joints, {len(gpios)} GPIOs')

# Cell files shipped with melfa_bringup must load.
for cell in sorted((bringup / 'config' / 'cells').glob('*.yaml')):
    try:
        loaded = load_cell(str(cell))
        stage.result(f'cell {cell.name} loads', True, f"{len(loaded['robots'])} robot(s)")
    except ConfigError as e:
        stage.result(f'cell {cell.name} loads', False, str(e))

# Broken cell files must be rejected with the expected message.
fixtures = TESTING / 'offline' / '02_static' / 'fixtures'
for bad in sorted(fixtures.glob('bad_*.yaml')):
    first = bad.read_text(encoding='utf-8').splitlines()[0]
    expected = first.split('expect:', 1)[1].strip() if 'expect:' in first else ''
    try:
        load_cell(str(bad))
        stage.result(f'cell {bad.name} rejected', False, 'loaded without error')
    except ConfigError as e:
        stage.result(f'cell {bad.name} rejected', expected in str(e), str(e))
stage.finish()
