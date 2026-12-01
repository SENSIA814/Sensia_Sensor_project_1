#!/usr/bin/env bash
set -eo pipefail
package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
cd "$package_dir/.."
exec /usr/bin/python3 -m mid360_lidar.ros_node --ros-args --params-file "$package_dir/config/mid360.yaml" "$@"
