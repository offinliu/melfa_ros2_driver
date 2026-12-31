#    COPYRIGHT (C) 2024 Mitsubishi Electric Corporation

#    Licensed under the Apache License, Version 2.0 (the "License");
#    you may not use this file except in compliance with the License.
#    You may obtain a copy of the License at

#        http://www.apache.org/licenses/LICENSE-2.0

#    Unless required by applicable law or agreed to in writing, software
#    distributed under the License is distributed on an "AS IS" BASIS,
#    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#    See the License for the specific language governing permissions and
#    limitations under the License.

"""Shared helpers for the MELFA bringup launch files.

Holds the robot model table, argument normalisation and the cell file
parser/validator, so that melfa_control.launch.py, melfa_cell.launch.py and
the test launch files all apply the same rules.
"""

import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory

_NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')
_PREFIX_RE = re.compile(r'^[A-Za-z0-9_]*$')
_CONTROLLER_TYPES = ('R', 'Q', 'D')
_HARDWARE_TYPES = ('mock', 'real', 'sim')


class ConfigError(RuntimeError):
    """Raised for an invalid launch argument or cell file."""


def load_models():
    path = os.path.join(get_package_share_directory('melfa_bringup'), 'config', 'robot_models.yaml')
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def get_model(model):
    models = load_models()
    if model not in models:
        raise ConfigError(
            f"Unknown robot_model '{model}'. Valid models: {', '.join(sorted(models))}")
    info = dict(models[model])
    info.setdefault('scara', False)
    info['name'] = model
    info['description_file'] = f'{model}/{model}.urdf.xacro'
    info['controllers_file'] = f'{model}_controllers.yaml'
    info['rviz_file'] = f'{model}.rviz'
    info['robot_controller'] = f'{model}_controller'
    joints = 4 if info['scara'] else 6
    joint_base = 'rh' if info['scara'] else 'rv'
    info['joints'] = [f'{model}_joint_{i}' for i in range(1, joints + 1)]
    info['initial_position_keys'] = [f'{joint_base}_joint_{i}' for i in range(1, joints + 1)]
    return info


def resolve_controller_type(model_info, requested):
    requested = (requested or '').strip().upper()
    if not requested:
        return model_info['default_controller_type']
    if requested not in _CONTROLLER_TYPES:
        raise ConfigError(f"controller_type '{requested}' is invalid, use R, Q or D.")
    if requested not in model_info['controller_types']:
        raise ConfigError(
            f"Model {model_info['name']} supports controller_type "
            f"{'/'.join(model_info['controller_types'])}, not '{requested}'.")
    return requested


def normalize_namespace(namespace):
    """Return the namespace without leading/trailing slashes ('' for none)."""
    ns = (namespace or '').strip().strip('/')
    for part in ns.split('/') if ns else []:
        if not _NAME_RE.match(part):
            raise ConfigError(
                f"Invalid namespace '{namespace}': each part must start with a letter and "
                "contain only letters, digits and '_'.")
    return ns


def validate_prefix(prefix):
    prefix = (prefix or '').strip()
    if not _PREFIX_RE.match(prefix):
        raise ConfigError(f"Invalid prefix '{prefix}': use only letters, digits and '_'.")
    return prefix


def controller_manager_name(namespace):
    ns = normalize_namespace(namespace)
    return f'/{ns}/controller_manager' if ns else '/controller_manager'


_FIND_RE = re.compile(r'\$\(find ([A-Za-z0-9_]+)\)')


def resolve_path(value):
    """Expand $(find <package>) and ~ in a file path; '' stays ''."""
    value = (value or '').strip()
    if not value:
        return ''
    value = _FIND_RE.sub(lambda m: get_package_share_directory(m.group(1)), value)
    value = os.path.expanduser(value)
    if not os.path.isfile(value):
        raise ConfigError(f"File '{value}' not found.")
    return value


def as_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('true', '1', 'yes', 'on')


def _pose(robot_name, pose):
    pose = pose or {}
    if not isinstance(pose, dict):
        raise ConfigError(f"robot '{robot_name}': pose must be a mapping with xyz and rpy.")
    result = {}
    for key in ('xyz', 'rpy'):
        values = pose.get(key, [0.0, 0.0, 0.0])
        if not isinstance(values, (list, tuple)) or len(values) != 3:
            raise ConfigError(f"robot '{robot_name}': pose.{key} must be a list of 3 numbers.")
        try:
            result[key] = [float(v) for v in values]
        except (TypeError, ValueError):
            raise ConfigError(f"robot '{robot_name}': pose.{key} must be a list of 3 numbers.")
    return result


def load_cell(path):
    """Read and validate a cell file. Returns a dict with 'cell' and 'robots'."""
    if not os.path.isabs(path) and not os.path.exists(path):
        candidate = os.path.join(get_package_share_directory('melfa_bringup'), 'config', 'cells', path)
        if os.path.exists(candidate):
            path = candidate
    if not os.path.exists(path):
        raise ConfigError(f"Cell file '{path}' not found (also looked in melfa_bringup/config/cells).")
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    cell = data.get('cell') or {}
    world_frame = str(cell.get('world_frame', 'world'))
    if not _NAME_RE.match(world_frame):
        raise ConfigError(f"cell.world_frame '{world_frame}' is not a valid frame name.")
    environment = resolve_path(cell.get('environment') or '')

    robots_in = data.get('robots')
    if not isinstance(robots_in, list) or not robots_in:
        raise ConfigError(f"Cell file '{path}' must contain a non-empty 'robots' list.")

    robots = []
    seen = {'name': {}, 'namespace': {}, 'prefix': {}, 'address': {}}
    for index, entry in enumerate(robots_in):
        if not isinstance(entry, dict):
            raise ConfigError(f'robots[{index}] must be a mapping.')
        name = str(entry.get('name', '')).strip()
        if not _NAME_RE.match(name):
            raise ConfigError(
                f"robots[{index}]: name '{name}' must start with a letter and contain only "
                "letters, digits and '_'.")
        model_info = get_model(str(entry.get('model', '')).strip())
        namespace = normalize_namespace(entry.get('namespace', name))
        prefix = validate_prefix(entry.get('prefix', f'{name}_'))

        hardware = entry.get('hardware') or {}
        hw_type = str(hardware.get('type', 'mock')).strip().lower()
        if hw_type not in _HARDWARE_TYPES:
            raise ConfigError(
                f"robot '{name}': hardware.type '{hw_type}' is invalid, use mock, real or sim.")
        controller_type = resolve_controller_type(model_info, hardware.get('controller_type', ''))
        robot_ip = str(hardware.get('ip', '192.168.0.20'))
        robot_port = int(hardware.get('port', 10000))

        robot = {
            'name': name,
            'model': model_info['name'],
            'namespace': namespace,
            'prefix': prefix,
            'pose': _pose(name, entry.get('pose')),
            'hardware_type': hw_type,
            'controller_type': controller_type,
            'robot_ip': robot_ip,
            'robot_port': robot_port,
            'packet_lost_log': int(hardware.get('packet_lost_log', 1)),
            'io_config': str(entry.get('io_config', 'custom_io_params.yaml')),
            'tool': resolve_path(str(entry.get('tool', '') or '')),
        }

        if name in seen['name']:
            raise ConfigError(f"Two robots are named '{name}'; each robot needs a unique name.")
        for key, value in (('name', name), ('namespace', namespace), ('prefix', prefix)):
            if value in seen[key]:
                raise ConfigError(
                    f"robots '{seen[key][value]}' and '{name}' use the same {key} '{value}'; "
                    f"each robot needs a unique {key}.")
            seen[key][value] = name
        if hw_type == 'real':
            address = (robot_ip, robot_port)
            if address in seen['address']:
                raise ConfigError(
                    f"robots '{seen['address'][address]}' and '{name}' both use "
                    f"{robot_ip}:{robot_port}; each real robot needs its own IP/port.")
            seen['address'][address] = name
        robots.append(robot)

    hw_types = {r['hardware_type'] for r in robots}
    if 'sim' in hw_types and len(hw_types) > 1:
        raise ConfigError('A cell cannot mix hardware.type sim with mock/real robots.')
    if any(r['namespace'] == '' for r in robots) and len(robots) > 1:
        raise ConfigError('Every robot in a multi-robot cell needs a non-empty namespace.')

    return {'path': path, 'world_frame': world_frame, 'environment': environment, 'robots': robots}
