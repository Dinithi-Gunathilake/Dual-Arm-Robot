#!/usr/bin/env bash
# =============================================================================
# build.sh — Convenience wrapper for colcon build + validation commands.
# Run from workspace root: dual_arm_ws/
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="${SCRIPT_DIR}"
ROS_DISTRO="humble"

echo "================================================"
echo " Dual-Arm Workspace Build"
echo " Workspace: ${WS_ROOT}"
echo "================================================"

# Source ROS 2
source /opt/ros/${ROS_DISTRO}/setup.bash

cd "${WS_ROOT}"

# Install any missing rosdep dependencies
echo "[rosdep] Installing missing dependencies..."
rosdep install --from-paths src --ignore-src -r -y

# Build all packages (or pass package names as arguments)
if [ $# -eq 0 ]; then
  echo "[colcon] Building all packages..."
  colcon build \
    --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release \
    --event-handlers console_direct+
else
  echo "[colcon] Building packages: $*"
  colcon build \
    --symlink-install \
    --packages-select "$@" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release \
    --event-handlers console_direct+
fi

echo ""
echo "✅  Build complete."
echo ""
echo "Source the workspace:"
echo "  source ${WS_ROOT}/install/setup.bash"
echo ""
echo "Phase 1 Validation:"
echo "  ros2 launch dual_arm_bringup webots.launch.py"
echo "  ros2 topic list | grep -E 'arm|joint|camera'"
echo "  ros2 topic echo /arm_a/joint_states --once"
echo "  ros2 topic echo /arm_b/joint_states --once"

