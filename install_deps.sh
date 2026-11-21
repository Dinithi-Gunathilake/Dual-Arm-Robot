#!/usr/bin/env bash
# =============================================================================
# install_deps.sh
# Phase 1 dependency installer for Ubuntu 22.04 + ROS 2 Humble.
#
# Run once from your home directory BEFORE building the workspace:
#   chmod +x install_deps.sh && ./install_deps.sh
# =============================================================================

set -euo pipefail

ROS_DISTRO="humble"
WEBOTS_VERSION="R2023b"

echo "============================================================"
echo " Dual-Arm Robot — Phase 1 Dependency Installer"
echo " ROS 2: ${ROS_DISTRO}  |  Webots: ${WEBOTS_VERSION}"
echo "============================================================"

# --- ROS 2 Humble (skip if already installed) --------------------------------
if ! command -v ros2 &>/dev/null; then
  echo "[1/6] Installing ROS 2 Humble desktop..."
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl gnupg lsb-release
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) \
    signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
    http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
  sudo apt-get update
  sudo apt-get install -y ros-${ROS_DISTRO}-desktop
else
  echo "[1/6] ROS 2 Humble already installed — skipping."
fi

# --- ros2_control stack ------------------------------------------------------
echo "[2/6] Installing ros2_control packages..."
sudo apt-get install -y \
  ros-${ROS_DISTRO}-ros2-control \
  ros-${ROS_DISTRO}-ros2-controllers \
  ros-${ROS_DISTRO}-controller-manager \
  ros-${ROS_DISTRO}-joint-state-broadcaster \
  ros-${ROS_DISTRO}-joint-trajectory-controller \
  ros-${ROS_DISTRO}-robot-state-publisher \
  ros-${ROS_DISTRO}-xacro

# --- Webots R2023b -----------------------------------------------------------
echo "[3/6] Installing Webots ${WEBOTS_VERSION}..."
if ! command -v webots &>/dev/null; then
  wget -q \
    "https://github.com/cyberbotics/webots/releases/download/${WEBOTS_VERSION}/webots_${WEBOTS_VERSION}_amd64.deb" \
    -O /tmp/webots.deb
  sudo apt-get install -y /tmp/webots.deb
  rm /tmp/webots.deb
else
  echo "  Webots already installed — skipping."
fi

# --- webots_ros2 (Humble branch) --------------------------------------------
echo "[4/6] Installing webots_ros2 packages..."
sudo apt-get install -y \
  ros-${ROS_DISTRO}-webots-ros2 \
  ros-${ROS_DISTRO}-webots-ros2-driver \
  ros-${ROS_DISTRO}-webots-ros2-control

# --- Build tools -------------------------------------------------------------
echo "[5/6] Installing build tools..."
sudo apt-get install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  python3-pip

# Initialise rosdep
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update

# --- Python deps (Phase 5 preview) ------------------------------------------
echo "[6/6] Installing Python dependencies..."
pip3 install --user \
  fastapi==0.111.1 \
  uvicorn[standard]==0.30.1 \
  websockets==12.0 \
  aiortc==1.9.0 \
  rclpy

echo ""
echo "✅  All Phase 1 dependencies installed."
echo ""
echo "Next steps:"
echo "  source /opt/ros/${ROS_DISTRO}/setup.bash"
echo "  cd dual_arm_ws"
echo "  colcon build --symlink-install"
echo "  source install/setup.bash"
echo "  ros2 launch dual_arm_bringup webots.launch.py"

