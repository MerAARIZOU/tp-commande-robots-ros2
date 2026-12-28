#!/usr/bin/env bash
set -euo pipefail

ROS_DISTRO="${1:-humble}"
WS_DIR="${2:-$HOME/ros2_ws}"

if [ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  echo "Erreur : /opt/ros/${ROS_DISTRO}/setup.bash introuvable."
  exit 1
fi

set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-numpy \
  "ros-${ROS_DISTRO}-xacro" \
  "ros-${ROS_DISTRO}-tf2-ros" \
  "ros-${ROS_DISTRO}-tf2-tools" \
  "ros-${ROS_DISTRO}-joint-state-publisher-gui" \
  "ros-${ROS_DISTRO}-robot-state-publisher" \
  "ros-${ROS_DISTRO}-rviz2"

# Paquets UR (à adapter si votre distribution apt fournit ur_description / ur_simulation_gz)
UR_APT_PKGS=(
  "ros-${ROS_DISTRO}-ur-description"
  "ros-${ROS_DISTRO}-ur-simulation-gz"
)

for pkg in "${UR_APT_PKGS[@]}"; do
  if apt-cache show "$pkg" >/dev/null 2>&1; then
    sudo apt install -y "$pkg"
  else
    echo "Avertissement : paquet apt '$pkg' introuvable pour ${ROS_DISTRO}. Vérifiez le dépôt UR."
  fi
done

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update

rosdep install --from-paths "${WS_DIR}/src" --ignore-src --rosdistro "${ROS_DISTRO}" -r -y