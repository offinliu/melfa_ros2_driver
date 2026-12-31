# melfa_ros2_driver

ROS 2 Jazzy driver for Mitsubishi MELFA robots: ros2_control hardware interface, GPIO controller, robot descriptions, bringup (single robot or multi-robot cells) and MoveIt configs.

## Where things live

| Path | What it is |
|---|---|
| `melfa_bringup/` | launch files, cell files, model table (ROS package) |
| `melfa_description/` | URDF/xacro, meshes, ros2_control and controller configs (ROS package) |
| `melfa_driver/` | ros2_control hardware interface and the real-time UDP protocol (ROS package) |
| `melfa_io_controllers/` | GPIO controller (ROS package) |
| `melfa_msgs/` | GPIO messages and services (ROS package) |
| `melfa_moveit_config/` | one generated MoveIt config package per model |
| [map/](map/AGENTS.md) | system map: what each part is and what a change hits |
| [testing/](testing/AGENTS.md) | staged test workspace (offline and RT ToolBox3) |
| `doc/`, `README.md` | user documentation |

## Route by task

| If you are | Go to |
|---|---|
| building or testing a change | [testing/AGENTS.md](testing/AGENTS.md) |
| changing or explaining a package | [map/AGENTS.md](map/AGENTS.md), then the cards it names |
| looking for user instructions | `README.md`, then `doc/` |
| contributing upstream | `CONTRIBUTING.md` (DCO sign-off on every commit) |

## The ROS 2 rule

Never move or rename anything inside a package: `package.xml`, `CMakeLists.txt`, and the folders their install rules, `package://`, `$(find ...)` and `FindPackageShare` paths name. Packages carry no `CONTEXT.md`; each states its purpose in `package.xml`, and the map describes it from outside.
