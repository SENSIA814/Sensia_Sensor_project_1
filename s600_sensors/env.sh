#!/usr/bin/env bash
# Load the same ROS domain, middleware and SDK paths as the acquisition services.
source "$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)/d457_camera/env.sh"
