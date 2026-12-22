#!/usr/bin/env bash
# Non-destructive ROS 2 build wrapper; also supports packages nested below src/.
set -eo pipefail

package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
requested="${1:-humble}"
case "$requested" in
  humble|jazzy|foxy) distro="$requested" ;;
  ROS2) distro="${ROS_DISTRO:-humble}" ;;
  *) echo "Usage: $0 [humble|jazzy|foxy|ROS2] (this archive has a ROS 2 manifest)" >&2; exit 2 ;;
esac
case "$distro" in
  humble|jazzy|foxy) ;;
  *) echo "Unsupported ROS 2 distribution: $distro" >&2; exit 2 ;;
esac
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != "$distro" ]]; then
  echo "ROS_DISTRO is $ROS_DISTRO; open a clean shell for $distro." >&2
  exit 2
fi
if [[ -z "${ROS_DISTRO:-}" ]]; then
  if [[ ! -r "/opt/ros/$distro/setup.bash" ]]; then
    echo "Missing /opt/ros/$distro/setup.bash" >&2
    exit 1
  fi
  source "/opt/ros/$distro/setup.bash"
fi

# Find the ancestor workspace src directory, rather than assuming ../../.
ancestor="$(dirname -- "$package_dir")"
while [[ "$ancestor" != / && "$(basename -- "$ancestor")" != src ]]; do
  ancestor="$(dirname -- "$ancestor")"
done
if [[ "$ancestor" == / ]]; then
  echo "Place livox_ros_driver2 below a colcon workspace's src directory." >&2
  exit 1
fi
workspace="$(dirname -- "$ancestor")"
if [[ ! -f "$package_dir/package.xml" ]]; then
  echo "Missing package.xml; restore it from package_ROS2.xml before building." >&2
  exit 1
fi
cd -- "$workspace"
printf 'Workspace: %s\nROS distribution: %s\n' "$workspace" "$distro"
exec colcon build --executor sequential --symlink-install \
  --packages-up-to livox_ros_driver2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 "-DDISTRO_ROS=$distro"
