#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
mkdir -p build
c++ -O3 -std=c++17 -Wall -Wextra -I/usr/hobot/include preview_video.cpp \
  -L/usr/hobot/lib -Wl,-rpath,/usr/hobot/lib -lmultimedia -o build/preview_video.new
mv build/preview_video.new build/preview_video
