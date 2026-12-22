#!/usr/bin/env bash
# Run the colcon test suites of the workspace and print a result summary.
#   ./scripts/test.sh                         # all packages
#   ./scripts/test.sh thunders_hardware       # one package
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
elif [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi

if [ ! -f "${WS_DIR}/install/setup.bash" ]; then
  echo "workspace not built yet - run scripts/build.sh first" >&2
  exit 1
fi

source "${WS_DIR}/install/setup.bash"
cd "${WS_DIR}"

colcon test "$@"
colcon test-result --verbose
