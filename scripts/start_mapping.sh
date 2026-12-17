#!/usr/bin/env bash
set -e
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "${S100_RUNTIME_ENV:-/opt/runtime/env.bash}" ]]; then
  source "${S100_RUNTIME_ENV:-/opt/runtime/env.bash}"
elif [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
fi
source "$WS_ROOT/install/setup.bash"
exec ros2 launch lidar_elevation mapping.launch.py "$@"
