#!/usr/bin/env bash
D457_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
if [[ -f "$D457_ROOT/d457_camera/native/build/install/share/ament_index/resource_index/packages/s600_preview_native" ]]; then
    export AMENT_PREFIX_PATH="$D457_ROOT/d457_camera/native/build/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
fi
export PYTHONPATH="$D457_ROOT/sdk/python:$D457_ROOT${PYTHONPATH:+:$PYTHONPATH}"
if [[ -d "$D457_ROOT/sdk/oak-python" ]]; then
    export PYTHONPATH="$D457_ROOT/sdk/oak-python:$PYTHONPATH"
fi
# Use the official V4L2/HID backend with S600's kernel drivers. The separately
# built Python binding has the same SDK ABI; do not select the RSUSB library.
export LD_LIBRARY_PATH="/opt/ros/jazzy/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
# Preserve a caller's custom DDS profile/middleware. This verified profile binds
# UDP solely to loopback; do not let ROS's localhost override replace it.
if [[ ( -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ||
        "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" == "$D457_ROOT/s600_sensors/fastdds_local.xml" ||
        "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" == "$D457_ROOT/s600_sensors/fastdds_shared.xml" ) &&
      -z "${FASTDDS_DEFAULT_PROFILES_FILE:-}" &&
      "${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" == rmw_fastrtps_* &&
      -r /proc/sys/net/core/rmem_max && -f "$D457_ROOT/s600_sensors/fastdds_local.xml" ]] &&
      (( $(</proc/sys/net/core/rmem_max) >= 16777216 )); then
    if [[ "${S600_DDS_TRANSPORT:-shared}" == udp ]]; then
        export FASTRTPS_DEFAULT_PROFILES_FILE="$D457_ROOT/s600_sensors/fastdds_local.xml"
    else
        export FASTRTPS_DEFAULT_PROFILES_FILE="$D457_ROOT/s600_sensors/fastdds_shared.xml"
    fi
    export ROS_LOCALHOST_ONLY=0
fi
export RCUTILS_LOGGING_USE_STDOUT=0
export RCUTILS_COLORIZED_OUTPUT=0
