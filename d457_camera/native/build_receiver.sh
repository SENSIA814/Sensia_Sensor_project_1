#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
if [[ -f /opt/ros/jazzy/setup.bash ]]; then source /opt/ros/jazzy/setup.bash;
elif [[ -f /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
cmake -S . -B build/receiver -DCMAKE_BUILD_TYPE=Release
cmake --build build/receiver -j2
cmake --install build/receiver --prefix "$PWD/build/install"
cp build/receiver/libpreview_receiver.so build/libpreview_receiver.so.new
mv build/libpreview_receiver.so.new build/libpreview_receiver.so
