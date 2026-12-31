# Test environment - where and how tests run

Rules every stage follows. Machine-specific values live in `setup/local.env`; this file says what they mean.

## WSL and the workspace
- Tests run inside WSL (Ubuntu 24.04, ROS 2 Jazzy in `/opt/ros/jazzy`). From Windows, `_tools/in_wsl.sh` forwards a script into the distro named `WSL_DISTRO`.
- The colcon workspace is `WS` (default `~/melfa_ws`) on the Linux filesystem. Its `src/melfa_ros2_driver` is a symlink to this repository, so the build always tests the checkout you are looking at. `01_build` refuses to run if the link points elsewhere.
- WSL networking must be NAT. Mirrored mode left the distro without any network on this PC (see `C:\Users\<you>\.wslconfig`).
- Offline runtime stages use `OFFLINE_DOMAIN`; RT ToolBox3 runtime stages use
  `RT_DOMAIN`. Both values come from `setup/local.env`.
  A previous ROS node can remain discoverable on a configured domain after its terminal
  closes. Before every runtime stage, close ROS/robot terminals, run
  `wsl.exe --shutdown` from Windows PowerShell, restart WSL, and verify
  `ros2 node list` is empty on the configured domain.

## Line endings
The Windows checkout uses `core.autocrlf=true`, so most files have CRLF endings. ROS tools accept that. The scripts in `_tools/` are kept LF by `testing/.gitattributes`; don't change that.

## Isolation between test runs and sessions
- Every pipeline uses its own `ROS_DOMAIN_ID` (`OFFLINE_DOMAIN`, `RT_DOMAIN` in `setup/local.env`). Two sessions testing at once in one distro must use different domains, or they see each other's `/rc1`, `/rc2` nodes.
- Scripts start launches in their own process group and stop only that group. Never `pkill` ROS processes distro-wide: other sessions' tests die with them.

## Trying the scripts themselves
To change a stage script without producing a misleading verdict, point it at a scratch runs folder and, if needed, other thresholds: `MELFA_TEST_RUNS=/tmp/... MELFA_TEST_ACCEPTANCE=/tmp/....yaml`. Every report of such a run says "Override ... (not a real run)". Real runs set neither, and nothing in `runs/` is ever marked passed by hand.

## Git information
Scripts read the commit with `git -c safe.directory='*' -c core.autocrlf=true`, because the repository is owned by Windows and checked out with CRLF.
