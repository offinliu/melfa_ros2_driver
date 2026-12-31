#!/usr/bin/env bash
# Run a _tools script inside WSL with ROS sourced, from Windows (Git Bash) or from WSL.
#   cd testing && _tools/in_wsl.sh <script.py|script.sh> [args...]
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TESTING="$(dirname "$HERE")"
SCRIPT="${1:?usage: _tools/in_wsl.sh <script> [args...]}"
shift

if [ -z "${WSL_DISTRO_NAME:-}" ]; then
  # Windows side: forward into the configured distro.
  DISTRO=Ubuntu
  for f in "$TESTING/setup/local.env" "$TESTING/setup/local.env.example"; do
    if [ -f "$f" ]; then
      DISTRO="$(sed -n 's/^WSL_DISTRO=\(.*\)$/\1/p' "$f" | tr -d '\r' | head -1)"
      break
    fi
  done
  case "$SCRIPT" in
    mock.py|gazebo.py|rt_single.py|rt_gpio.py|rt_multi.py)
      # Runtime stages use OFFLINE_DOMAIN or RT_DOMAIN. A clean WSL shutdown removes
      # controller managers, robot_description publishers and manual ROS nodes.
      wsl.exe --shutdown
      ;;
  esac
  WIN_TESTING="$(cd "$TESTING" && pwd -W)"
  ARGS=""
  for a in "$@"; do ARGS="$ARGS $(printf '%q' "$a")"; done
  exec wsl.exe -d "${DISTRO:-Ubuntu}" -- bash -lc "cd \"\$(wslpath -a '$WIN_TESTING')\" && bash _tools/in_wsl.sh $SCRIPT$ARGS"
fi

# Inside WSL.
ENV_FILE="$TESTING/setup/local.env"
[ -f "$ENV_FILE" ] || ENV_FILE="$TESTING/setup/local.env.example"
# Values already in the environment win over the file (one-off overrides).
while IFS='=' read -r key value; do
  [[ -z "$key" || "$key" == \#* ]] && continue
  [ -z "${!key+x}" ] && export "$key=$value"
done < <(tr -d '\r' < "$ENV_FILE")
WS="${WS/#\~/$HOME}"
export WS TESTING
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
set -u
cd "$TESTING"
case "$SCRIPT" in
  *.py) exec python3 -u "_tools/$SCRIPT" "$@" ;;
  *.sh) exec bash "_tools/$SCRIPT" "$@" ;;
  *) echo "unknown script type: $SCRIPT" >&2; exit 2 ;;
esac
