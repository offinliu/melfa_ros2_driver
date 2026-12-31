# Setup questionnaire - configure this PC once

Copy `setup/local.env.example` to `setup/local.env` (it is not committed) and fill it in from the answers. No run asks these again.

1. Which WSL distro has ROS 2 Jazzy, and where is the colcon workspace? (`WSL_DISTRO`, `WS`) Its `src/melfa_ros2_driver` must link to this repository; `01_build` prints the command if it doesn't.
2. Which ROS domains may tests use without disturbing anything else on this PC? (`OFFLINE_DOMAIN`, `RT_DOMAIN`) See `_shared/environment.md`.
3. Is the RT ToolBox3 simulator installed on this PC and set up for ROS? (`RT_ENABLED`; `false` until it is.)
4. Where does it listen? `auto` for the Windows host seen from WSL, and one port per simulator instance. (`RT_HOST`, `RT_PORTS`) See `_shared/rt-toolbox3.md`.
5. Which robot model/controller type does the first RT ToolBox3 project simulate, and which IO config file applies? (`RT_MODEL`, `RT_CONTROLLER_TYPE`, `RT_IO_CONFIG`)
6. Which robot model/controller type does the second RT ToolBox3 project simulate? (`RT_MODEL_2`, `RT_CONTROLLER_TYPE_2`)
