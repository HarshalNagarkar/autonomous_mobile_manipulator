#!/usr/bin/env bash
# Porter • STET302 mobile manipulator • Ubuntu 24.04 / ROS 2 Jazzy
set -eo pipefail
. /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 24.04 ]]; then
  echo "This launcher requires Ubuntu 24.04 (Noble)." >&2
  exit 1
fi
if [[ "${1:-}" != --headless && -z "${DISPLAY:-}" ]]; then
  echo "Open Terminal inside your Ubuntu graphical desktop." >&2
  exit 1
fi
cd "$(dirname "$0")"
read -ra deps <<< "$(tr '\n' ' ' <packages)"
missing=()
for pkg in "${deps[@]}"; do
  if [[ $(dpkg-query -W -f='${db:Status-Status}' "$pkg" 2>/dev/null || :) != installed ]]; then missing+=("$pkg"); fi
done
if (( ${#missing[@]} )); then
  echo "Installing missing Ubuntu and ROS packages. Internet and administrator access are needed."
  admin=()
  if (( EUID != 0 )); then admin=(sudo); sudo -v; fi
  apt_install() {
    "${admin[@]}" env DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=3 -y --no-remove --no-install-recommends install "$@"
  }
  if ! grep -qsE 'packages\.ros\.org/ros2/ubuntu' /etc/apt/sources.list /etc/apt/sources.list.d/*.{list,sources}; then
    "${admin[@]}" apt-get -o Acquire::Retries=3 update
    apt_install ca-certificates curl gnupg software-properties-common
    "${admin[@]}" add-apt-repository -y -n universe
    keyfile=$(mktemp)
    trap 'rm -f "$keyfile"' EXIT
    curl -fsSL --retry 3 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o "$keyfile"
    gpg --show-keys --with-colons "$keyfile" | grep -q 'C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654' || { echo "Unexpected ROS signing key. Check the official ROS Jazzy installation guide."; exit 1; }
    "${admin[@]}" install -m 0644 "$keyfile" /usr/share/keyrings/porter-ros.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/porter-ros.gpg] http://packages.ros.org/ros2/ubuntu noble main" | "${admin[@]}" tee /etc/apt/sources.list.d/porter-ros2.list >/dev/null
  fi
  "${admin[@]}" apt-get -o Acquire::Retries=3 update
  apt_install "${deps[@]}"
fi
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION="porter_$$_$UID"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export ROS_DOMAIN_ID="${PORTER_DOMAIN:-42}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export QT_QPA_PLATFORM=xcb QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=2
mkdir -p run
echo 'Preparing the gripper plugin and the Gazebo world…'
cmake -S ros2_ws/src/robot_control -B build >run/cmake.log
cmake --build build -j1 >run/build.log
cd ros2_ws/src
export PYTHONPATH="$PWD/robot_mission/config:$PWD/robot_perception/robot_perception:$PYTHONPATH"
/usr/bin/python3 robot_simulation/scripts/scene.py
exec /usr/bin/python3 -u robot_bringup/scripts/stack.py "$@"
