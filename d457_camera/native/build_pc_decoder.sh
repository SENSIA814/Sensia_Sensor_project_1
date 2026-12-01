#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
mkdir -p build
c++ -O3 -std=c++17 -Wall -Wextra -fPIC -shared video_decode.cpp \
  $(pkg-config --cflags --libs libavcodec libavutil libswscale) -o build/libvideo_decode.so.new
mv build/libvideo_decode.so.new build/libvideo_decode.so
