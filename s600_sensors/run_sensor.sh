#!/usr/bin/env bash
set -eo pipefail
sensor_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$sensor_root/d457_camera/env.sh"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
case "${1:-}" in
  n300) exec /usr/bin/python3 -u -m n300_imu.ros_node --ros-args --params-file "$sensor_root/sensor_config/n300.yaml" ;;
  mid360) exec /usr/bin/python3 -u -m mid360_lidar.ros_node --ros-args --params-file "$sensor_root/sensor_config/mid360.yaml" ;;
  *) echo 'Usage: run_sensor.sh n300|mid360' >&2; exit 2 ;;
esac
