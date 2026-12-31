<img src="./figures/MELFA_t.png" width="400" height="98"> <img src="./figures/ROS-AP-logo.png" width="208" height="98">


# __MELFA ROS2 Usage__

MELFA ROS2 is designed to interface the CR800 robot controller with the ROS 2 so that program developers and researchers can build and reuse their own programs to control the MELFA externally.

## __1. Installation__

This manual is for <u>__ROS 2 Jazzy__</u> on <u>__Ubuntu 24.04 LTS Noble__</u> using __rtexc api version 1.0__. For more information regarding __rtexc api__, please refer to [CR750/CR751 Series Controller, CR800 Series Controller Ethernet Function Instruction Manual](https://www.mitsubishielectric.com/fa/download/search.page?mode=manual&kisyu=/robot&q=CR750%2FCR751%20Series%20Controller%2C%20CR800%20Series%20Controller%20Ethernet%20Function%20Instruction%20Manual&sort=0&style=0&lang=2&category1=0&filter_discontinued=0&filter_bundled=0) from [Robot Industrial/Collaborative Robot MELFA Manual](https://www.mitsubishielectric.com/fa/download/search.page?mode=manual&kisyu=/robot).

### __Build and Install__

1. Create your MELFA workspace
```
mkdir -p ~/melfa_ws/src
cd ~/melfa_ws/src
source /opt/ros/jazzy/setup.bash
```
Download a tested Jazzy release tag from the [MELFA ROS2 Driver releases](https://github.com/MitsubishiElectric/melfa_ros2_driver/releases) and extract it into your working directory.

The official repository page currently exposes a Humble branch. Do not use `git clone -b humble` for Jazzy. A Jazzy branch name has not been confirmed in this migration checkout, so use a tested Jazzy release tag. If the maintainer later confirms a Jazzy branch, use that exact branch name in a normal `git clone -b <branch>` command. Only tested release tags are covered by after-sales support.


2. Install MoveIt Servo and CHOMP

```
sudo apt install ros-jazzy-moveit-planners-chomp
sudo apt install ros-jazzy-chomp-motion-planner
sudo apt install ros-jazzy-moveit-servo
```

3. Update package dependency sources

```
cd ~/melfa_ws
rosdep update
```

3. Install dependencies

```
cd ~/melfa_ws
rosdep install -r --from-paths . --ignore-src --rosdistro jazzy -y
```

4. Build the packages

```
cd ~/melfa_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

5. Remember to source the workspace

```
source install/setup.bash
```

In every new terminal, source Jazzy first, then the workspace:

```
source /opt/ros/jazzy/setup.bash
source ~/melfa_ws/install/setup.bash
```

## __2. View robot URDF__

1. To view the robot, run the following command. The command will launch __Joint State Publisher__ for you use.

```
ros2 launch melfa_description view_rv7frl.launch.py 
```

To see the current generic bringup arguments:

```
ros2 launch melfa_bringup melfa_control.launch.py --show-args
```

</br>
  <img src="./figures/view_robot.png" width="1000" height="630">

</br>

## __3. Launch ros2_control and MoveIt__

1. Launch robot arm in RViz2 simulation (the controller_type and robot_ip values do not affect simulation outcomes) [Terminal 1]

```
ros2 launch melfa_bringup melfa_control.launch.py robot_model:=rv7frl use_fake_hardware:=true controller_type:=R robot_ip:=192.168.3.100
```
#### Or you can try with a [real robot](./rt_real_setup.md) or [RT ToolBox3 simulator](./rt_sim_setup.md). If you have not created your RT ToolBox3 project file, refer to [this guide](./rt_toolbox3_setup.md)
</div>

1. Launch a robot arm with a real robot or RT ToolBox3 simulator. The controller type (`R`, `Q`, or `D`) and robot IP must match the actual robot or simulator [Terminal 1].

```
ros2 launch melfa_bringup melfa_control.launch.py robot_model:=rv7frl use_fake_hardware:=false controller_type:=R robot_ip:=192.168.3.100
```

For mock/RViz simulation:

```
ros2 launch melfa_bringup melfa_control.launch.py robot_model:=rv7frl use_fake_hardware:=true controller_type:=R
```

</br>

  <img src="./figures/rv7frl_bringup.png" width="1000" height="500">

</br>

1. Launch MoveIt. [Terminal 2]

```
ros2 launch melfa_rv7frl_moveit_config rv7frl_moveit.launch.py
```

</br>

  <img src="./figures/rv7frl_moveit.png" width="1000" height="500">

</br>

## __4. Examples of I/O operations using command line interface__

This section will guide you through a simple demo of melfa_io_controllers using RT ToolBox3 simulator

### __RT ToolBox3 I/O Monitoring__

1. Expand __Simulation__ &rArr; __Monitor__ &rArr; __Signal__. _Double click_ to open __General Purpose Signal__. On the far right of the window, _select_ __Monitor Setting__. Use the following settings as shown. Input settings do not matter as we will not be using it.

```
Output Signal: 900
Lines: 8
```

</br>

  <img src="./figures/io_mon.png" width="960" height="540">

</br>

2. Open __Operation Panel__ from the _Workspace_ panel on the left by _double clicking_. _Click_ on __HAND__ to expand the __Operation Panel__ to show hand state.

</br>

  <img src="./figures/hand_open.png" width="960" height="540">

</br>

You are now ready to try the __I/O Controller Demo__.

### __I/O Controller Demo__

1. Launch the RV-7FRL with controller type R. This command connects to either the configured RT ToolBox3 simulator or real robot according to `robot_ip` [Terminal 1].

```
ros2 launch melfa_bringup melfa_control.launch.py robot_model:=rv7frl use_fake_hardware:=false controller_type:=R robot_ip:=192.168.3.100
```

</br>

  <img src="./figures/rv7frl_bringup.png" width="1000" height="500">

</br>

2. To view the enabled IO interfaces

```
ros2 topic echo /gpio_controller/io_control_mode
```

</br>

  <img src="./figures/echo_gpio.png" width="800" height="500">

</br>

3. To enable desired IO interfaces [Below command lets user to read/write hand_io_interface, plc_link_io_interface, safety_io_interface, io_unit_interface, misc1_io_interface, misc2_io_interface, misc3_io_interface] [Terminal 2]

```
ros2 service call /gpio_controller/configure_mode melfa_msgs/srv/ModeConfigure '{hand_io_interface: true, plc_link_io_interface: true, safety_io_interface: true, io_unit_interface: true, misc1_io_interface: true, misc2_io_interface: true, misc3_io_interface: true}'
```

4. To configure IO, use GPIO configure service [Terminal 2]

```
# Fields Required
uint16 bitid
string mode
uint16 bitdata
uint16 bitmask
---
bool success
```
| Parameter | Description                 |
| --------- | --------------------------- |
| bitid     | Address of first bit        |
| mode      | IO Mode                     |
| bitdata   | Data to be sent in uint16_t |
| bitmask   | Bit mask for bitdata        |

| IO Mode   | Description          |
| --------- | -------------------- |
| READ_OUT  | Reads Output Signal  |
| READ_IN   | Reads Input Signal   |
| WRITE_OUT | Writes Output Signal |


Example 4.1: Writing Hand output value to close Hand port 1:

```
ros2 service call /gpio_controller/configure_gpio melfa_msgs/srv/GpioConfigure '{bitid: 900, mode: "WRITE_OUT", bitdata: 0b10, bitmask: 0b11}'
```

<br>

  <img src="./figures/hand1_close.png" width="960" height="540">

</br>

To observe changes in Hand IO interface [Terminal 3]

```
ros2 topic echo /gpio_controller/hand_io_state
```

Example 4.2 Writing Hand output value to toggle all Hand ports:</br>
Close all hands

```
ros2 service call /gpio_controller/configure_gpio melfa_msgs/srv/GpioConfigure '{bitid: 900, mode: "WRITE_OUT", bitdata: 0b10101010, bitmask: 0xFFFF}'
```

</br>

  <img src="./figures/hand_close.png" width="960" height="540">

</br>

To observe changes in Hand IO interface [Terminal 3]

```
ros2 topic echo /gpio_controller/hand_io_state
```

Open all hands

```
ros2 service call /gpio_controller/configure_gpio melfa_msgs/srv/GpioConfigure '{bitid: 900, mode: "WRITE_OUT", bitdata: 0b01010101, bitmask: 0xFFFF}'
```

</br>

  <img src="./figures/hand_open.png" width="960" height="540">

</br>

To observe changes in Hand IO interface [Terminal 3]

```
ros2 topic echo /gpio_controller/hand_io_state
```

Example 4.3: Reading PLC link output value. Output:10048 reflects Output:900. [Note: bitdata and bitmask doesn't affect "READ_OUT" and "READ IN" mode]

```
ros2 service call /gpio_controller/configure_gpio melfa_msgs/srv/GpioConfigure '{bitid: 10048, mode: "READ_OUT", bitdata: 0x0, bitmask: 0x0}'
```

To observe changes in PLC link IO interface [Terminal 4]

```
ros2 topic echo /gpio_controller/plc_link_io_state
```

Example 4.4: To configure using Topic

| IO Mode   | bit_recv_type | bit_send_type | bitmask |
| --------- | ------------- | ------------- | ------- |
| READ_OUT  | MXT_IO_OUT    | MXT_IO_OUT    | 0x0     |
| READ_IN   | MXT_IO_IN     | MXT_IO_NULL   | 0x0     |
| WRITE_OUT | MXT_IO_OUT    | MXT_IO_OUT    | 0xFFFF  |

```
ros2 topic pub /gpio_controller/gpio_command melfa_msgs/msg/GpioCommand '{bitid: 900, bitmask: 0xF00F, bit_recv_type: "MXT_IO_OUT", bit_send_type: "MXT_IO_OUT", bitdata: 0xFF}'

```

</br>

  <img src="./figures/io_mask.png" width="960" height="540">

</br>

Example 4.5: To configure IO control mode [Below command lets user read or write only hand_io_interface and safety_io_interface and disables plc_link_io_interface]

```
ros2 service call /gpio_controller/configure_mode melfa_msgs/srv/ModeConfigure '{hand_io_interface: true, plc_link_io_interface: false, safety_io_interface: true, io_unit_interface: true, misc1_io_interface: true, misc2_io_interface: true, misc3_io_interface: true}'

```

Note: The above command disables any read or write operation for the plc_link_io_interface. To enable again, repeat the service call with plc_link_io_interface as "true"

## __5. Launch MoveIt Servo__

Launch robot driver simulation or real robot [Terminal 1]

```
ros2 launch melfa_bringup melfa_control.launch.py robot_model:=rv7frl use_fake_hardware:=false controller_type:=R robot_ip:=192.168.3.100 launch_servo:=true
```

Launch moveit config [Terminal 2]

```
ros2 launch melfa_rv7frl_moveit_config rv7frl_moveit.launch.py
```

Launch Servo Keyboard Input [Terminal 3]

```
ros2 run melfa_rv7frl_moveit_config servo_keyboard_input
```

## __6. Multi-robot cells__

A multi-robot cell is defined by a YAML file and launched with `melfa_cell.launch.py`. The cell file gives every robot:

- A unique `name`, namespace, and joint/link/GPIO prefix.
- A robot model and base pose in a shared `world_frame`.
- Hardware type: `mock`, `real`, or `sim`.
- Real-hardware IP, port, controller type, and IO configuration when `type: real`.
- Optional fixed cell geometry and an optional end-effector tool.

Every robot in a multi-robot cell needs a non-empty namespace. The default namespace is the robot `name`, and the default prefix is `<name>_`. Keep these unique. The cell launcher creates one controller manager, controller set, GPIO set, and robot state publisher per robot.

To see the current cell-launch arguments:

```
ros2 launch melfa_bringup melfa_cell.launch.py --show-args
```

The `cell` argument accepts either a file name in `melfa_bringup/config/cells` or an absolute/relative path to a YAML file.

### Shipped mock-hardware examples

Launch two different robot models on a table:

```
ros2 launch melfa_bringup melfa_cell.launch.py cell:=two_different_models.yaml
```

<img src="./figures/multi_robot_mock_different_rviz_clean.png" width="1000" height="570">

RViz view of the shipped mock cell: `rc1` RV-7FRL and `rc2` RV-4FR on a shared table.

Launch two RV-4FR robots of the same model, with a gripper on the first:

```
ros2 launch melfa_bringup melfa_cell.launch.py cell:=two_same_models.yaml
```

<img src="./figures/multi_robot_mock_same_gripper_rviz.png" width="1000" height="570">

RViz view of the shipped same-model mock cell. The first RV-4FR has the example gripper tool.

Both examples use `hardware.type: mock`, so they do not require robot controllers or RT ToolBox3.

To move one robot in a mock or real cell, use the test trajectory launcher in a separate terminal:

```
ros2 launch melfa_bringup test_joint_trajectory_controller.launch.py namespace:=rc1 robot_model:=rv7frl prefix:=rc1_
```

Move the second robot in another terminal:

```
ros2 launch melfa_bringup test_joint_trajectory_controller.launch.py namespace:=rc2 robot_model:=rv4fr prefix:=rc2_
```

<img src="./figures/multi_robot_mock_moved_rviz.png" width="1000" height="570">

RViz view after running the predefined test trajectory on both mock robots. Each robot moves independently in the shared cell.

The test launcher sends a predefined trajectory. Use it only when the robot or simulation is safe to move.

### Shipped Gazebo cell

Launch two robots in one Gazebo world:

```
ros2 launch melfa_bringup melfa_cell.launch.py cell:=two_robots_sim.yaml
```

For a headless Gazebo server:

```
ros2 launch melfa_bringup melfa_cell.launch.py cell:=two_robots_sim.yaml gz_args:="-r -s -v 2 empty.sdf"
```

Gazebo simulated robots have no MELFA GPIO controller. A cell with `hardware.type: sim` cannot mix simulated robots with `mock` or `real` robots.

### Custom real-robot cell

Copy [cell_template.yaml](../melfa_bringup/config/cells/cell_template.yaml) and edit it for your robots. For example:

```yaml
cell:
  world_frame: world

robots:
  - name: rc1
    model: rv7frl
    namespace: rc1
    prefix: rc1_
    pose:
      xyz: [0.0, 0.0, 0.0]
      rpy: [0.0, 0.0, 0.0]
    hardware:
      type: real
      ip: 192.168.3.100
      port: 10000
      controller_type: R
      packet_lost_log: 1
    io_config: custom_io_params.yaml

  - name: rc2
    model: rv4fr
    namespace: rc2
    prefix: rc2_
    pose:
      xyz: [1.2, 0.0, 0.0]
      rpy: [0.0, 0.0, 3.14159265]
    hardware:
      type: real
      ip: 192.168.3.101
      port: 10000
      controller_type: D
      packet_lost_log: 1
    io_config: custom_io_params.yaml
```

<img src="./figures/multi_robot_cell_rviz_clean.png" width="1000" height="570">

RViz view of the actual configured RT ToolBox3 setup: `rc1` RV-4FRL-R on UDP 10000 and `rc2` RV-7FRL-D on UDP 10100, connected to two simulator instances.

<img src="./figures/multi_robot_real_moved_rviz.png" width="1000" height="570">

RViz view after running the predefined test trajectory on the actual configured RT ToolBox3 setup. The two robots move in distinct poses without sharing a namespace or prefix.

The YAML example above is a generic real-robot template with two different IP addresses. The screenshots show the actual configured RT ToolBox3 setup, which uses one Windows host address with ports 10000 and 10100. Every real robot must have a unique IP/port pair. Confirm the controller type supports the selected model.

Launch the custom cell with its path:

```
ros2 launch melfa_bringup melfa_cell.launch.py cell:=/absolute/path/to/two_real.yaml
```

To start without the cell RViz window:

```
ros2 launch melfa_bringup melfa_cell.launch.py cell:=/absolute/path/to/two_real.yaml start_rviz:=false
```

Before launching real hardware:

- Confirm the robot controllers, IP addresses, ports, and controller types.
- Confirm the real-time external-control program is running.
- Keep the robot work area clear and enable the safety stop.
- Do not disable `packet_lost_log` for real robots.
- Use a separate, tested MoveIt configuration or a custom cell application for multi-robot planning. The shipped MoveIt packages are configured for one robot.

## __7. Gazebo Harmonic__

The current Jazzy simulation workflow uses ROS-Gazebo packages with Gazebo Harmonic. Install the Jazzy ROS-Gazebo integration and ros2_control Gazebo plugin:

```
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control
```

Source Jazzy and the workspace, then launch the RV-7FRL in Gazebo:

```
ros2 launch melfa_bringup melfa_control.launch.py robot_model:=rv7frl use_sim:=true controller_type:=R
```

Launch MoveIt with simulated time:

```
ros2 launch melfa_rv7frl_moveit_config rv7frl_moveit.launch.py use_sim_time:=true
```

The old Gazebo-Fortress YAML line-swapping workaround is not part of the current Jazzy/Harmonic workflow. The two-robot Gazebo cell is not yet documented as verified in this migration checkout. If a Jazzy build still requires a model-specific workaround, stop and report the exact file/lines instead of applying the old Fortress instructions.

### Other guides:
- [Home page](./../README.md)
- [MELFA ROS2 user guide](./melfa_ros2_driver.md) : Usage and Installation of MELFA ROS2.
- [RT ToolBox3 Setup](./rt_toolbox3_setup.md) : Create your first RT ToolBox3 Project File for ROS 2.
- [RT ToolBox3 Simulator Setup](./rt_sim_setup.md) : Connect to RT ToolBox3 simulator as if it is a real robot.
- [RT ToolBox3 Real Robot Setup](./rt_real_setup.md): Connect to a MELFA robot.