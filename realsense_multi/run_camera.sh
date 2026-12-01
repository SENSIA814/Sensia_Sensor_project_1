#!/usr/bin/env bash
set -e
source "$(dirname -- "$0")/../d457_camera/env.sh"
cd "$D457_ROOT"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=2
exec python3 -u -m realsense_multi.run "$1"
