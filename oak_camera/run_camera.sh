#!/usr/bin/env bash
set -eo pipefail
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root_dir/s600_sensors/env.sh"
exec /usr/bin/python3 -u -m oak_camera.node --camera "$1"
