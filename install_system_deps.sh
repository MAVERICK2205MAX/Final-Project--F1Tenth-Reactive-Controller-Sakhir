#!/usr/bin/env bash
set -euo pipefail

if [[ "${EUID}" -ne 0 ]]; then
  echo "Please run with sudo: sudo bash $0"
  exit 1
fi

export DEBIAN_FRONTEND=noninteractive

echo "[1/5] Enabling Ubuntu universe and installing prerequisites..."
apt-get update
apt-get install -y --no-install-recommends \
  software-properties-common \
  curl \
  gnupg \
  lsb-release \
  ca-certificates \
  unzip \
  mesa-utils \
  python3-pip \
  python3-dev \
  python3-tk \
  python3-pil \
  libgl1-mesa-glx

add-apt-repository -y universe || true

echo "[2/5] Adding ROS 2 Humble apt repository..."
curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "${UBUNTU_CODENAME}") main" \
  > /etc/apt/sources.list.d/ros2.list

echo "[3/5] Installing ROS 2 Humble Desktop, Nav2 map tools, rosbag2, and build tools..."
apt-get update
apt-get install -y \
  ros-humble-desktop \
  ros-humble-ackermann-msgs \
  ros-humble-nav2-map-server \
  ros-humble-nav2-lifecycle-manager \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-teleop-twist-keyboard \
  ros-humble-rosbag2 \
  ros-humble-rosbag2-storage-default-plugins \
  ros-humble-tf2-geometry-msgs \
  python3-colcon-common-extensions \
  python3-rosdep

echo "[4/5] Initializing rosdep..."
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  rosdep init
fi

echo "[5/5] System dependencies installed successfully."
