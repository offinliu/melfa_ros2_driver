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

"""Bring up a whole robot cell from one cell file.

Every robot gets its own namespace (controller manager, controllers, GPIO set,
robot_state_publisher) and its own prefix (unique joint/link/GPIO names), and is
placed in the cell's shared world frame. One RViz window shows the whole cell.

    ros2 launch melfa_bringup melfa_cell.launch.py cell:=two_different_models.yaml

`cell` is a path, or a file name in melfa_bringup/config/cells. See
melfa_bringup/config/cells/cell_template.yaml for the format.
"""

import copy
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from melfa_bringup.robot_config import as_bool, load_cell

ENVIRONMENT_NAMESPACE = 'cell_environment'


def _rviz_config(cell, has_environment):
    """Build an RViz config showing every robot (and the environment) of the cell."""
    template_path = os.path.join(get_package_share_directory('melfa_description'), 'rviz',
                                 f"{cell['robots'][0]['model']}.rviz")
    with open(template_path, 'r', encoding='utf-8') as f:
        config = yaml.safe_load(f)

    manager = config['Visualization Manager']
    displays = manager['Displays']
    model_template = next(d for d in displays if d.get('Class') == 'rviz_default_plugins/RobotModel')
    others = [d for d in displays if d.get('Class') != 'rviz_default_plugins/RobotModel']

    def robot_model_display(name, namespace):
        display = copy.deepcopy(model_template)
        display['Name'] = name
        display['Description Topic']['Value'] = f'/{namespace}/robot_description'
        display['Description Topic']['Durability Policy'] = 'Transient Local'
        display['Links'] = {'All Links Enabled': True, 'Expand Joint Details': False,
                            'Expand Link Details': False, 'Expand Tree': False,
                            'Link Tree Style': 'Links in Alphabetic Order'}
        return display

    new_displays = others
    if has_environment:
        new_displays.append(robot_model_display('Cell environment', ENVIRONMENT_NAMESPACE))
    for robot in cell['robots']:
        new_displays.append(robot_model_display(f"{robot['name']} ({robot['model']})",
                                                robot['namespace']))
    new_displays.append({'Class': 'rviz_default_plugins/TF', 'Enabled': False, 'Name': 'TF',
                         'Show Names': True, 'Show Axes': True, 'Show Arrows': False,
                         'Marker Scale': 0.3, 'Value': False})
    manager['Displays'] = new_displays
    manager['Global Options']['Fixed Frame'] = cell['world_frame']

    handle, path = tempfile.mkstemp(prefix='melfa_cell_', suffix='.rviz')
    with os.fdopen(handle, 'w', encoding='utf-8') as f:
        yaml.safe_dump(config, f, sort_keys=False)
    return path


def _launch_setup(context):
    cell = load_cell(context.launch_configurations['cell'])
    robots = cell['robots']
    use_sim = robots[0]['hardware_type'] == 'sim'
    if any(r['namespace'] == ENVIRONMENT_NAMESPACE for r in robots):
        raise RuntimeError(f"Namespace '{ENVIRONMENT_NAMESPACE}' is reserved for the cell environment.")

    control_launch = os.path.join(get_package_share_directory('melfa_bringup'), 'launch',
                                  'melfa_control.launch.py')
    actions = []

    for robot in robots:
        xyz, rpy = robot['pose']['xyz'], robot['pose']['rpy']
        launch_arguments = {
            'robot_model': robot['model'],
            'namespace': robot['namespace'],
            'prefix': robot['prefix'],
            'parent_frame': cell['world_frame'],
            'x': str(xyz[0]), 'y': str(xyz[1]), 'z': str(xyz[2]),
            'roll': str(rpy[0]), 'pitch': str(rpy[1]), 'yaw': str(rpy[2]),
            'tool': robot['tool'],
            'use_sim': str(use_sim).lower(),
            'use_fake_hardware': str(robot['hardware_type'] == 'mock').lower(),
            'robot_ip': robot['robot_ip'],
            'robot_port': str(robot['robot_port']),
            'controller_type': robot['controller_type'],
            'controller_config': robot['io_config'],
            'packet_lost_log': str(robot['packet_lost_log']),
            'start_rviz': 'false',
            'start_gz': 'false',
        }
        actions.append(GroupAction(
            scoped=True,
            actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(control_launch),
                                              launch_arguments=launch_arguments.items())],
        ))

    if cell['environment']:
        description = Command([FindExecutable(name='xacro'), ' ', cell['environment'],
                               ' ', f"world_frame:={cell['world_frame']}"])
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=ENVIRONMENT_NAMESPACE,
            output='both',
            parameters=[{'robot_description': ParameterValue(description, value_type=str),
                         'use_sim_time': use_sim}],
        ))

    if use_sim:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': context.launch_configurations['gz_args']}.items(),
        ))
        actions.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{
                'config_file': os.path.join(get_package_share_directory('melfa_bringup'),
                                            'config', 'ros_gz_bridge.yaml'),
                'qos_overrides./tf_static.publisher.durability': 'transient_local',
            }],
            output='screen',
        ))

    if as_bool(context.launch_configurations['start_rviz']):
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_cell',
            output='log',
            arguments=['-d', _rviz_config(cell, bool(cell['environment']))],
            parameters=[{'use_sim_time': use_sim}],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cell', description='Cell file: a path, or a file name in '
                              'melfa_bringup/config/cells.'),
        DeclareLaunchArgument('start_rviz', default_value='true',
                              description='Start one RViz window showing the whole cell.'),
        DeclareLaunchArgument('gz_args', default_value='-r -v 4 empty.sdf',
                              description='Gazebo arguments for sim cells (add -s for headless).'),
        OpaqueFunction(function=_launch_setup),
    ])
