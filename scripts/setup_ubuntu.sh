#!/usr/bin/env bash
# One-time setup on Ubuntu 24.04 (native or WSL2): install dependencies, copy the
# workspace out of the Windows folder, build and run the unit tests.
#
#   bash scripts/setup_ubuntu.sh                  # run from the project folder
#   bash scripts/setup_ubuntu.sh --install-ros    # also install ROS 2 Jazzy itself
#   bash scripts/setup_ubuntu.sh --from "/mnt/f/ROS2 projects/Final project/<folder>" --ws ~/ftl_ws
#   bash scripts/setup_ubuntu.sh --bashrc         # also add 'source' lines to ~/.bashrc
#
# The project is copied to --ws (default ~/ftl_ws) because building on a Windows
# drive (/mnt/c, /mnt/f) from WSL is very slow. Edit on Windows, then run
# scripts/sync_from_windows.sh to bring changes over.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/_common.sh"

SRC="$(cd "$HERE/.." && pwd)"
WS="$FTL_DEFAULT_WS"
INSTALL_ROS=0; BASHRC=0; SKIP_APT=0; SKIP_TESTS=0
while [ $# -gt 0 ]; do
  case "$1" in
    --from) SRC="$2"; shift 2 ;;
    --ws) WS="$2"; shift 2 ;;
    --install-ros) INSTALL_ROS=1; shift ;;
    --bashrc) BASHRC=1; shift ;;
    --skip-apt) SKIP_APT=1; shift ;;
    --skip-tests) SKIP_TESTS=1; shift ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    *) die "unknown option: $1" ;;
  esac
done
WS="${WS/#\~/$HOME}"
[ -d "$SRC/src/ftl_bringup" ] || die "not a project folder (no src/ftl_bringup): $SRC"

# ------------------------------------------------------------------ platform
. /etc/os-release
if [ "${VERSION_CODENAME:-}" != "noble" ]; then
  warn "this is ${PRETTY_NAME:-unknown}; ROS 2 Jazzy binaries need Ubuntu 24.04 (noble)."
  read -r -p "continue anyway? [y/N] " a; [ "${a,,}" = "y" ] || exit 1
fi
IS_WSL=0; grep -qi microsoft /proc/version 2>/dev/null && IS_WSL=1
info "platform: ${PRETTY_NAME}$([ $IS_WSL = 1 ] && echo ' (WSL)')"
info "source:    $SRC"
info "workspace: $WS"

# ---------------------------------------------------------------- ROS itself
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  [ $INSTALL_ROS = 1 ] || die "ROS 2 Jazzy is not installed. Re-run with --install-ros, or follow
       https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html"
  info "installing ROS 2 Jazzy (official apt repository)"
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository -y universe
  ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
                           | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  [ -n "$ROS_APT_SOURCE_VERSION" ] || die "could not query ros-apt-source version (network?)"
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  sudo apt-get update
  sudo apt-get install -y ros-jazzy-desktop
fi

# -------------------------------------------------------------- dependencies
APT_PKGS=(
  ros-jazzy-ros-gz
  ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-description
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander
  ros-jazzy-nav2-map-server
  ros-jazzy-robot-localization ros-jazzy-slam-toolbox
  ros-jazzy-teleop-twist-keyboard ros-jazzy-rqt-robot-monitor ros-jazzy-tf2-tools
  ros-jazzy-rosbag2-storage-default-plugins
  python3-colcon-common-extensions python3-rosdep python3-pytest python3-yaml rsync
)
if [ $SKIP_APT = 0 ]; then
  info "installing apt packages"
  sudo apt-get update
  if ! sudo apt-get install -y "${APT_PKGS[@]}"; then
    warn "bulk install failed, trying one by one"
    MISSING=()
    for p in "${APT_PKGS[@]}"; do sudo apt-get install -y "$p" >/dev/null 2>&1 || MISSING+=("$p"); done
    [ ${#MISSING[@]} = 0 ] || die "could not install: ${MISSING[*]}"
  fi
  if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
  rosdep update
fi

# ---------------------------------------------- Gazebo models from Fuel
# turtlebot3_world.world includes 'Ground Plane' and 'Sun' from fuel.gazebosim.org.
# Download them now so later launches work offline (otherwise: no ground).
source_ros
for m in "Ground Plane" "Sun"; do
  gz fuel download -u "https://fuel.gazebosim.org/1.0/OpenRobotics/models/$m" >/dev/null 2>&1 \
    && info "Gazebo model cached: $m" \
    || warn "could not download Gazebo model '$m' (needs internet on first launch)"
done

# ---------------------------------------------------------- copy workspace
mkdir -p "$WS"
if [ "$(cd "$SRC" && pwd)" != "$(cd "$WS" && pwd)" ]; then
  info "copying project -> $WS"
  rsync -a "${FTL_EXCLUDES[@]}" "$SRC"/ "$WS"/
  printf '%s\n' "$SRC" > "$WS/.ftl_source"     # used by sync / save_map to copy back
fi
normalize_eol "$WS/src"; normalize_eol "$WS/scripts"
chmod +x "$WS"/scripts/*.sh

# ------------------------------------------------------------------- build
source_ros
cd "$WS"
info "rosdep install"
rosdep install --from-paths src --ignore-src -y --rosdistro jazzy
info "colcon build"
colcon build --symlink-install
if [ $SKIP_TESTS = 0 ]; then
  info "unit tests"
  colcon test --event-handlers console_direct- || true
  colcon test-result --verbose || die "unit tests failed (see above)"
fi

# ------------------------------------------------------------------ bashrc
if [ $BASHRC = 1 ] && ! grep -q '# >>> ftl_ws >>>' ~/.bashrc; then
  cat >> ~/.bashrc <<RC
# >>> ftl_ws >>>
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
export TURTLEBOT3_MODEL=burger
# <<< ftl_ws <<<
RC
  info "added ROS + workspace to ~/.bashrc"
fi

cat <<NEXT

$(info "setup complete")
Next steps (each in its own terminal, after: source $WS/install/setup.bash):

  1. Smoke test       ros2 launch ftl_bringup sim.launch.py
                      ros2 run ftl_bringup smoke_test
  2. Build the map    ros2 launch ftl_bringup mapping.launch.py
                      ros2 run teleop_twist_keyboard teleop_twist_keyboard
                      bash $WS/scripts/save_map.sh
  3. Navigation       ros2 launch ftl_bringup nav.launch.py
  4. Experiment       ros2 launch ftl_bringup nav.launch.py scenario:=imu_gyro_drift run_route:=true record:=true
$([ $IS_WSL = 1 ] && echo "
WSL: Gazebo/RViz windows need WSLg (Windows 11). If Gazebo crashes or is black,
     try: export LIBGL_ALWAYS_SOFTWARE=1   or run headless:=true")
NEXT
