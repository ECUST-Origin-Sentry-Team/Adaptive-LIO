#!/usr/bin/env bash
set -euo pipefail

run_root() {
  if [ "${EUID:-$(id -u)}" -eq 0 ]; then
    "$@"
  else
    sudo "$@"
  fi
}

# 1. Configure ROS 2 Jazzy apt repository on Ubuntu 24.04 (Noble)
if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
  run_root mkdir -p /usr/share/keyrings
  curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    | run_root tee /usr/share/keyrings/ros-archive-keyring.gpg > /dev/null
fi

if [ ! -f /etc/apt/sources.list.d/ros2.list ]; then
  UBUNTU_CODENAME="$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")"
  ARCH="$(dpkg --print-architecture)"
  echo "deb [arch=${ARCH} signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${UBUNTU_CODENAME} main" \
    | run_root tee /etc/apt/sources.list.d/ros2.list > /dev/null
fi

# 2. Install required ROS 2 Jazzy, C++, and Python apt packages if any are missing
REQUIRED_PKGS=(
  build-essential
  cmake
  git
  pkg-config
  python3-colcon-common-extensions
  python3-rosdep
  python3-numpy
  python3-scipy
  python3-yaml
  python3-pip
  libeigen3-dev
  libpcl-dev
  libceres-dev
  libgoogle-glog-dev
  libgflags-dev
  libyaml-cpp-dev
  libopencv-dev
  libsuitesparse-dev
  libapr1-dev
  ros-jazzy-ros-base
  ros-jazzy-ament-cmake-auto
  ros-jazzy-ament-lint-auto
  ros-jazzy-ament-lint-common
  ros-jazzy-pcl-conversions
  ros-jazzy-tf2-geometry-msgs
  ros-jazzy-message-filters
  ros-jazzy-rosbag2
  ros-jazzy-rosbag2-storage-mcap
  ros-jazzy-rosbag2-storage-default-plugins
)

MISSING_PKGS=()
for pkg in "${REQUIRED_PKGS[@]}"; do
  if ! dpkg-query -W -f='${Status}\n' "$pkg" 2>/dev/null | grep -qx 'install ok installed'; then
    MISSING_PKGS+=("$pkg")
  fi
done

if [ "${#MISSING_PKGS[@]}" -gt 0 ]; then
  run_root apt-get update
  run_root env DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${MISSING_PKGS[@]}"
fi

# 3. Install Python rosbags for benchmark/replay utilities under Ubuntu system Python
if ! /usr/bin/python3 -c 'import rosbags' 2>/dev/null; then
  /usr/bin/python3 -m pip install --no-input --break-system-packages --no-warn-script-location rosbags
fi

# 4. Configure ~/.bashrc idempotently for non-interactive and interactive shells
touch ~/.bashrc
sed -i '/^case \$- in$/,/^esac$/d' ~/.bashrc 2>/dev/null || true

ROS_BLOCK_START='# >>> adaptive-lio ros2 jazzy env >>>'
if ! grep -qF "$ROS_BLOCK_START" ~/.bashrc; then
  cat <<'EOF' >> ~/.bashrc

# >>> adaptive-lio ros2 jazzy env >>>
# Ensure Ubuntu system Python (/usr/bin/python3) precedes pyenv shims for ROS 2 Jazzy compatibility.
case ":$PATH:" in
  *:/opt/pyenv/shims:*|*:/opt/pyenv/bin:*)
    _clean_path=$(printf '%s' "$PATH" | tr ':' '\n' | grep -vxE '/opt/pyenv/(shims|bin)' | paste -sd ':' -)
    export PATH="${_clean_path}:/opt/pyenv/shims:/opt/pyenv/bin"
    unset _clean_path
    ;;
esac
case ":$PATH:" in
  *:"$HOME/.local/bin":*) ;;
  *) export PATH="$PATH:$HOME/.local/bin" ;;
esac
if [ -f /opt/ros/jazzy/setup.bash ]; then
  _had_nounset=0
  if [[ $- == *u* ]]; then
    _had_nounset=1
    set +u
  fi
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  if [ "$_had_nounset" -eq 1 ]; then
    set -u
  fi
  unset _had_nounset
fi
# <<< adaptive-lio ros2 jazzy env <<<
EOF
fi

# 5. Activate ROS 2 Jazzy in the current shell and build livox_ros_driver2 + adaptive_lio
case ":$PATH:" in
  *:/opt/pyenv/shims:*|*:/opt/pyenv/bin:*)
    _clean_path=$(printf '%s' "$PATH" | tr ':' '\n' | grep -vxE '/opt/pyenv/(shims|bin)' | paste -sd ':' -)
    export PATH="${_clean_path}:/opt/pyenv/shims:/opt/pyenv/bin"
    unset _clean_path
    ;;
esac
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}" \
  colcon build --symlink-install --packages-up-to adaptive_lio --cmake-args -DBUILD_TESTING=ON
