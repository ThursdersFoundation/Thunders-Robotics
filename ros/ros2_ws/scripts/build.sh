#!/usr/bin/env bash
# Build the Thunders ROS 2 workspace with colcon.
#   ./scripts/build.sh                     # all packages
#   ./scripts/build.sh --packages-select thunders_control
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ -z "${ROS_DISTRO:-}" ] && [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
elif [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
else
  echo "error: no ROS 2 distribution found under /opt/ros" >&2
  exit 1
fi

cd "${WS_DIR}"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo "$@"
echo
echo "done: source ${WS_DIR}/install/setup.bash to use the workspace"
