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

"""Bring up a rh6frh5520 with ros2_control.

Kept for compatibility: this is melfa_control.launch.py with robot_model:=rh6frh5520.
All of its arguments (namespace, prefix, x/y/z/roll/pitch/yaw, use_fake_hardware,
robot_ip, controller_type, ...) can be passed here too; run
'ros2 launch melfa_bringup melfa_control.launch.py --show-args' to list them.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('melfa_bringup'), 'launch', 'melfa_control.launch.py')),
            launch_arguments={'robot_model': 'rh6frh5520'}.items(),
        )
    ])
