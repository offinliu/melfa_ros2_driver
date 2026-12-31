#  Multi-robot mock GPIO setup for melfa_io_controllers.
#
#  Starts one mock robot per namespace (default: rc1, rc2). Each robot gets
#    - its own robot_state_publisher  (/<ns>/robot_state_publisher)
#    - its own controller manager     (/<ns>/controller_manager)
#    - its own gpio_controller        (/<ns>/gpio_controller)
#  and a complete, prefixed set of GPIO interfaces (<ns>_hand_io/..., <ns>_ctrl/ctrl_type, ...).
#
#  Usage:
#    ros2 launch melfa_io_controllers multi_robot_gpio.launch.py
#    ros2 launch melfa_io_controllers multi_robot_gpio.launch.py robots:=rc1,rc2,rc3

import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

THIS_DIR = os.path.dirname(os.path.realpath(__file__))
XACRO_FILE = os.path.join(THIS_DIR, 'mock_gpio_robot.urdf.xacro')
CONTROLLERS_TEMPLATE = os.path.join(THIS_DIR, 'mock_gpio_controllers.yaml')


def robot_actions(namespace, ctrl_type='1.0', io_mode='127.0'):
    """Return the actions that bring up one namespaced mock robot."""
    prefix = namespace + '_'

    robot_description = xacro.process_file(
        XACRO_FILE,
        mappings={'prefix': prefix, 'ctrl_type': ctrl_type, 'io_mode': io_mode},
    ).toxml()

    # Substitute the prefix into the shared controllers yaml template.
    with open(CONTROLLERS_TEMPLATE, 'r') as f:
        controllers_yaml = f.read().replace('$(var prefix)', prefix)
    fd, controllers_file = tempfile.mkstemp(prefix=f'{namespace}_controllers_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write(controllers_yaml)

    cm = f'/{namespace}/controller_manager'
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{'robot_description': ParameterValue(robot_description, value_type=str)}],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            parameters=[controllers_file],
            remappings=[('~/robot_description', 'robot_description')],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=['gpio_controller', '-c', cm],
            output='screen',
        ),
    ]


def launch_setup(context, *args, **kwargs):
    robots_arg = LaunchConfiguration('robots').perform(context)
    robots = [r.strip() for r in robots_arg.split(',') if r.strip()]
    actions = []
    for ns in robots:
        actions += robot_actions(ns)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robots', default_value='rc1,rc2',
            description='Comma-separated robot namespaces; prefix is "<ns>_".'),
        OpaqueFunction(function=launch_setup),
    ])
