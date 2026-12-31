# RT ToolBox3 simulator - rules for the rt-toolbox3 pipeline

## Simulator only
These stages command motion and write outputs. They are for the RT ToolBox3 simulator, never for a real robot. `01_preflight` refuses any `RT_HOST` other than the Windows host seen from WSL, unless `RT_HOST_IS_SIMULATOR=true` is set on purpose (a simulator on another PC). Testing a real robot is a separate, manual procedure (`doc/rt_real_setup.md`).

## Where the simulator runs
- RT ToolBox3 runs on Windows. From WSL (NAT networking) the Windows host is the default gateway, `ip route | awk '/default/ {print $3}'`; `RT_HOST=auto` uses it.
- Windows Firewall must let RT ToolBox3 receive UDP on each simulator port (default 10000). `01_preflight` looks for an inbound UDP rule on the port and warns if it finds none; an application rule for RT ToolBox3 also works.
- Each simulator instance needs its own port (`RT_PORTS`, comma separated). Set the port in the RT ToolBox3 project's real-time external control settings; see `doc/rt_sim_setup.md` and `doc/rt_toolbox3_setup.md`.

## What the project must match
`RT_MODEL` and `RT_CONTROLLER_TYPE` in `setup/local.env` must match the robot and controller of the RT ToolBox3 project, and the project must have the ROS real-time control program running (MXT command enabled). A mismatch shows as a failed activation or wrong joint values.

## Driver settings
- Simulator tests use `packet_lost_log:=0`; the warning stream is disabled for the simulator because packet-loss logging can interfere with controller startup. Never disable it for a real robot.
- Motion steps are small (`motion.simulator_revolute_step`), from the pose the simulator reports.
