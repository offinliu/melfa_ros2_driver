# How to walk the map

Start at [objects/CONTEXT.md](objects/CONTEXT.md), pick a cluster by the question, open its `_index.md`, then one card. Each card names its owning file (`entity`), why it has its shape, what it is connected to, and what a change to it hits.

## Universes

| Universe | Meaning |
|---|---|
| `live` | in force; build and cite against it |
| `leftover` | still present and used, no longer the main path; touch only when that path is in scope |
| `ghost` | named or declared but not wired; never build against it |

## Names that mean two things

| Word | Here it means | Not |
|---|---|---|
| controller (MELFA) | the robot controller box, type R, Q or D: the `controller_type` argument | a ros2_control controller |
| controller (ros2_control) | a plugin the controller manager runs, e.g. `<model>_controller` (`robot_controller` argument), `gpio_controller` | the robot controller box |
| prefix | text prepended to joint, link and GPIO names (`rc1_`), unique per robot in one TF tree | a ROS namespace |
| namespace | ROS namespace of one robot's controller manager, controllers and topics (`/rc1`) | a frame or joint prefix |
| fake / mock hardware | `use_fake_hardware:=true` = `mock_components/GenericSystem` | Gazebo (`use_sim:=true`) |
| GPIO | the MELFA IO groups: hand, PLC link, safety, IO unit, misc1-3, plus IO mode and controller type | Linux GPIO pins |
| rtexc / MXT | Mitsubishi's real-time external control UDP protocol (`melfa_driver`) | ROS messages |
| cell | one or more robots in a shared world frame, described by a cell file | a single robot launch |

## Card freshness

`status: stub` cards hold frontmatter only; slice 2 fills them. A `verified` card carries the date and commit it was checked against; anything older than the files it cites is `stale` until rechecked.
