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

"""Bring up one MELFA robot with ros2_control.

Works for every model in melfa_bringup/config/robot_models.yaml. For
multi-robot setups give each robot its own `namespace` (one controller
manager, one GPIO set and one set of controllers per robot) and its own
`prefix` (unique joint/link names in the shared TF tree), and place it with
`parent_frame` and `x y z roll pitch yaw`. melfa_cell.launch.py does this for
a whole cell from one cell file.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue

from melfa_bringup.robot_config import (as_bool, controller_manager_name, get_model,
                                        normalize_namespace, resolve_controller_type,
                                        resolve_path, validate_prefix)

# (name, default, description). An empty default means "use the model's default".
ARGUMENTS = [
    ('robot_model', '', 'Robot model, e.g. rv7frl. See melfa_bringup/config/robot_models.yaml.'),
    ('namespace', '', 'Namespace for this robot\'s controller manager, controllers, GPIO '
     'controller and robot_state_publisher. Required for multi-robot setups.'),
    ('prefix', '', 'Prefix for joint, link and GPIO names, unique per robot in a shared TF '
     'tree (e.g. rc1_).'),
    ('parent_frame', 'world', 'Frame the robot base is attached to.'),
    ('x', '0.0', 'Base position in parent_frame [m].'),
    ('y', '0.0', 'Base position in parent_frame [m].'),
    ('z', '0.0', 'Base position in parent_frame [m].'),
    ('roll', '0.0', 'Base orientation in parent_frame [rad].'),
    ('pitch', '0.0', 'Base orientation in parent_frame [rad].'),
    ('yaw', '0.0', 'Base orientation in parent_frame [rad].'),
    ('tool', '', 'Optional end effector xacro defining macro melfa_tool(prefix, parent); '
     '$(find pkg) is allowed.'),
    ('runtime_config_package', 'melfa_description',
     'Package with the controller configuration in its "config" folder.'),
    ('controllers_file', '', 'Controllers YAML file (default <model>_controllers.yaml).'),
    ('description_package', 'melfa_description', 'Package with the robot URDF/xacro files.'),
    ('description_file', '', 'URDF/xacro file (default <model>/<model>.urdf.xacro).'),
    ('use_sim', 'false', 'Start the robot in Gazebo simulation.'),
    ('use_fake_hardware', 'true', 'Use mock hardware that mirrors commands to states.'),
    ('robot_controller', '', 'Trajectory controller to start (default <model>_controller).'),
    ('start_rviz', 'true', 'Start RViz2 for this robot.'),
    ('robot_ip', '192.168.0.20', 'Robot IP.'),
    ('robot_port', '10000', 'Robot port.'),
    ('initial_positions_file', '', 'Initial positions file for simulation (default per model).'),
    ('controller_config', 'custom_io_params.yaml', 'IO limits and IO control mode file.'),
    ('controller_type', '', 'MELFA controller type R, Q or D (default per model).'),
    ('launch_servo', 'false', 'Activate the forward position controller for MoveIt Servo.'),
    ('packet_lost_log', '1', 'Enable/disable packet lost warning. DO NOT DISABLE WHEN USING '
     'A REAL ROBOT.'),
    ('start_gz', 'true', 'With use_sim: also start Gazebo and the clock bridge. Set to false '
     'when Gazebo is already running (multi-robot simulation).'),
    ('gz_args', '-r -v 4 empty.sdf', 'Gazebo arguments (add -s for a headless server).'),
]


def _launch_setup(context):
    arg = {name: context.launch_configurations.get(name, default) for name, default, _ in ARGUMENTS}

    model = get_model(arg['robot_model'].strip())
    namespace = normalize_namespace(arg['namespace'])
    prefix = validate_prefix(arg['prefix'])
    controller_type = resolve_controller_type(model, arg['controller_type'])
    use_sim = as_bool(arg['use_sim'])
    use_fake_hardware = as_bool(arg['use_fake_hardware'])
    cm_name = controller_manager_name(namespace)
    robot_controller = arg['robot_controller'] or model['robot_controller']

    description_share = get_package_share_directory(arg['description_package'])
    runtime_share = get_package_share_directory(arg['runtime_config_package'])
    controllers_path = os.path.join(runtime_share, 'config',
                                    arg['controllers_file'] or model['controllers_file'])
    initial_positions_path = os.path.join(
        description_share, 'config', arg['initial_positions_file'] or model['initial_positions_file'])
    controller_config_path = os.path.join(description_share, 'config', arg['controller_config'])
    description_path = os.path.join(description_share, 'urdf',
                                    arg['description_file'] or model['description_file'])
    rviz_config_path = os.path.join(description_share, 'rviz', model['rviz_file'])

    # The controllers YAML uses $(var prefix). ros2_control_node gets it through
    # ParameterFile(allow_substs=True); Gazebo's plugin reads the file directly, so it
    # gets a copy with the substitutions already applied.
    controllers_param_file = ParameterFile(controllers_path, allow_substs=True)
    simulation_controllers = ''
    if use_sim:
        # launch_ros deletes its own temporary file when the ParameterFile object is
        # garbage collected, so keep a copy that lives as long as the launch.
        substituted = ParameterFile(controllers_path, allow_substs=True)
        with open(substituted.evaluate(context), 'r', encoding='utf-8') as f:
            content = f.read()
        del substituted
        handle, simulation_controllers = tempfile.mkstemp(
            prefix=f"melfa_{namespace.replace('/', '_') or model['name']}_controllers_",
            suffix='.yaml')
        with os.fdopen(handle, 'w', encoding='utf-8') as f:
            f.write(content)

    xacro_args = {
        'prefix': prefix,
        'namespace': namespace,
        'parent_frame': arg['parent_frame'],
        'x': arg['x'], 'y': arg['y'], 'z': arg['z'],
        'roll': arg['roll'], 'pitch': arg['pitch'], 'yaw': arg['yaw'],
        'tool': resolve_path(arg['tool']),
        'use_sim': str(use_sim).lower(),
        # GPIOs need the real MELFA hardware interface; Gazebo has none.
        'use_fake_hardware': str(use_fake_hardware or use_sim).lower(),
        'robot_ip': arg['robot_ip'],
        'robot_port': arg['robot_port'],
        'initial_positions_file': initial_positions_path,
        'controller_config': controller_config_path,
        'controller_type': controller_type,
        'launch_servo': arg['launch_servo'],
        'simulation_controllers': simulation_controllers,
        'packet_lost_log': arg['packet_lost_log'],
    }
    command = [FindExecutable(name='xacro'), ' ', description_path]
    for key, value in xacro_args.items():
        command += [' ', f'{key}:=', str(value)]
    robot_description_content = Command(command)
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)}
    sim_time = {'use_sim_time': use_sim}

    actions = []

    if not use_sim:
        actions.append(Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            parameters=[controllers_param_file],
            remappings=[('~/robot_description', 'robot_description')],
            output={'stdout': 'screen', 'stderr': 'screen'},
        ))

    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        output='both',
        parameters=[robot_description, sim_time],
    ))

    # Gazebo's controller manager only switches controllers once the simulation steps, which
    # can take longer than the spawner's default 5 s while Gazebo is still loading.
    switch_timeout = ['--switch-timeout', '60'] if use_sim else []

    def spawner(controller, *extra):
        return Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[controller, '--controller-manager', cm_name, *switch_timeout, *extra],
            parameters=[sim_time],
        )

    joint_state_broadcaster_spawner = spawner('joint_state_broadcaster')
    robot_controller_spawner = spawner(robot_controller)
    forward_position_controller_spawner = spawner('forward_position_controller', '--inactive')
    actions.append(joint_state_broadcaster_spawner)

    # The GPIO controller needs the real MELFA hardware interface.
    if not use_fake_hardware and not use_sim:
        actions.append(spawner('gpio_controller'))

    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=joint_state_broadcaster_spawner, on_exit=[robot_controller_spawner])))
    actions.append(RegisterEventHandler(OnProcessStart(
        target_action=robot_controller_spawner, on_start=[forward_position_controller_spawner])))

    if as_bool(arg['launch_servo']):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=forward_position_controller_spawner,
            on_exit=[ExecuteProcess(
                cmd=['ros2', 'control', 'switch_controllers', '-c', cm_name,
                     '--deactivate', robot_controller, '--activate', 'forward_position_controller'],
                output='screen')])))

    if as_bool(arg['start_rviz']):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[Node(
                package='rviz2',
                executable='rviz2',
                namespace=namespace,
                name='rviz2',
                output='log',
                arguments=['-d', rviz_config_path],
                parameters=[sim_time],
            )])))

    if use_sim:
        if as_bool(arg['start_gz']):
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
                launch_arguments={'gz_args': arg['gz_args']}.items(),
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
        actions.append(Node(
            package='ros_gz_sim',
            executable='create',
            namespace=namespace,
            output='screen',
            arguments=['-topic', 'robot_description',
                       '-name', namespace.replace('/', '_') or model['name'],
                       '-allow_renaming', 'true'],
        ))

    return actions


def generate_launch_description():
    declared = [DeclareLaunchArgument(name, default_value=default, description=description)
                for name, default, description in ARGUMENTS]
    return LaunchDescription(declared + [OpaqueFunction(function=_launch_setup)])
