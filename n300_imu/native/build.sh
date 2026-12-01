#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
mkdir -p build
g++ -std=c++17 -O3 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fPIC -shared \
  -I/usr/include/eigen3 eskf.cpp -o build/libn300_eskf.so.tmp
mv build/libn300_eskf.so.tmp build/libn300_eskf.so
