#    COPYRIGHT (C) 2025 Mitsubishi Electric Corporation

#    Licensed under the Apache License, Version 2.0 (the "License");
#    you may not use this file except in compliance with the License.
#    You may obtain a copy of the License at

#        http://www.apache.org/licenses/LICENSE-2.0

#    Unless required by applicable law or agreed to in writing, software
#    distributed under the License is distributed on an "AS IS" BASIS,
#    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#    See the License for the specific language governing permissions and
#    limitations under the License.
# Contributor(s):
#   Cao Feng
#
# Description: After a robot has been loaded, this will execute a series of trajectories.
#
# Without arguments it uses test_file as is. With robot_model (and namespace/prefix
# for a robot of a cell) the controller name and joint names are derived, so the
# same goals file works for any 6-axis robot:
#   ros2 launch melfa_bringup test_joint_trajectory_controller.launch.py \
#       namespace:=rc1 robot_model:=rv4fr prefix:=rc1_

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from melfa_bringup.robot_config import (ConfigError, get_model, normalize_namespace,
                                        validate_prefix)


def _launch_setup(context):
    cfg = context.launch_configurations
    test_file = cfg['test_file']
    if not os.path.isabs(test_file):
        test_file = os.path.join(get_package_share_directory('melfa_bringup'), 'config', test_file)
    with open(test_file, 'r', encoding='utf-8') as f:
        params = yaml.safe_load(f)['publisher_joint_trajectory_controller']['ros__parameters']

    namespace = normalize_namespace(cfg['namespace'])
    if cfg['robot_model']:
        model = get_model(cfg['robot_model'])
        prefix = validate_prefix(cfg['prefix'])
        goal_lengths = {len(params[g]['positions']) for g in params['goal_names']}
        if goal_lengths != {len(model['joints'])}:
            raise ConfigError(
                f"{test_file} has goals for {sorted(goal_lengths)} joints, but {model['name']} "
                f"has {len(model['joints'])}. Pass a matching test_file.")
        controller = f"{model['name']}_controller"
        params['controller_name'] = f'{namespace}/{controller}' if namespace else controller
        params['joints'] = [prefix + joint for joint in model['joints']]
        params['check_starting_point'] = False
        params.pop('starting_point_limits', None)

    return [Node(
        package='ros2_controllers_test_nodes',
        executable='publisher_joint_trajectory_controller',
        name='publisher_joint_trajectory_controller',
        namespace=namespace,
        parameters=[params],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('test_file', default_value='test_goal_publishers_config.yaml',
                              description='Goals file, a path or a file in melfa_bringup/config.'),
        DeclareLaunchArgument('robot_model', default_value='',
                              description='Robot model; derives controller and joint names.'),
        DeclareLaunchArgument('namespace', default_value='',
                              description='Namespace of the robot (multi-robot).'),
        DeclareLaunchArgument('prefix', default_value='',
                              description='Joint name prefix of the robot (multi-robot).'),
        OpaqueFunction(function=_launch_setup),
    ])
