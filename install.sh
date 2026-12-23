#!/usr/bin/env bash
# Installs what LangRobot needs on Ubuntu 22.04 and builds it.
#   ./install.sh                 shows what is missing, asks, installs it, builds
#   ./install.sh --check         only shows what is missing (exit code 1 if something is)
#   ./install.sh --underlay DIR  use the Nav2 of another workspace, DIR = its install folder, instead of the Ubuntu packages
set -u
cd "$(dirname "$(readlink -f "$0")")" || exit 1
CHECK=0 UNDERLAY=''
while [ $# -gt 0 ]; do
  case $1 in
    --check) CHECK=1;;
    --underlay) UNDERLAY=${2:-}; [ -f "$UNDERLAY/setup.bash" ] || { echo "error: $UNDERLAY has no setup.bash" >&2; exit 2; }; shift;;
    *) sed -n 2,5p "$0"; exit 2;;
  esac
  shift
done

. /etc/os-release
[ "${VERSION_ID:-}" = 22.04 ] || echo "note: made and tested on Ubuntu 22.04, this is ${PRETTY_NAME:-unknown}"
if ! apt-cache show ros-humble-desktop >/dev/null 2>&1; then
  echo "error: Ubuntu does not know the ROS 2 Humble packages yet. Add the ROS repository first:" >&2
  echo "       https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html" >&2
  exit 1
fi

PACKAGES=(ros-humble-desktop python3-colcon-common-extensions python3-rosdep python3-numpy python3-scipy python3-opencv python3-yaml
  python3-psutil python3-pytest ffmpeg
  ros-humble-ros-gz-sim ros-humble-ros-gz-bridge ros-humble-gz-ros2-control           # Gazebo Fortress comes with these
  ros-humble-ros2-controllers ros-humble-controller-manager ros-humble-ackermann-steering-controller
  ros-humble-slam-toolbox ros-humble-robot-localization ros-humble-xacro ros-humble-rmw-fastrtps-cpp ros-humble-rosbag2-compression-zstd
  libserial-dev)
[ -n "$UNDERLAY" ] || PACKAGES+=(ros-humble-navigation2 ros-humble-nav2-bringup)
MISSING=()
for p in "${PACKAGES[@]}"; do
  [ "$(dpkg-query -W -f='${db:Status-Status}' "$p" 2>/dev/null)" = installed ] || MISSING+=("$p")
done
if [ ${#MISSING[@]} -gt 0 ]; then
  echo "missing: ${MISSING[*]}"
  [ "$CHECK" = 1 ] && exit 1
  read -r -p "Install these with sudo apt-get? (y/n) " a
  [ "$a" = y ] || { echo "nothing was installed"; exit 1; }
  sudo apt-get update && sudo apt-get install -y "${MISSING[@]}" || { echo "error: apt-get failed, see above" >&2; exit 1; }
else
  echo "every system package is installed"
  [ "$CHECK" = 1 ] && exit 0
fi

if [ -n "$UNDERLAY" ]; then
  { grep -v '^LANGROBOT_UNDERLAY=' .langrobot.env 2>/dev/null; echo "LANGROBOT_UNDERLAY=$(readlink -f "$UNDERLAY")"; } > .langrobot.env.new
  mv .langrobot.env.new .langrobot.env
fi
./langrobot build && ./langrobot doctor && echo "ready: ./langrobot"
