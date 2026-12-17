#!/bin/bash
set -eo pipefail
dir=$(dirname "$(realpath "$0")")
out=$1
mkdir "$out/input"
cp "$HOME"/robotarm_bags/g10-prescan-20261215-1759/{geometry.yaml,observer.yaml,metadata.json,map.checkpoint} "$out/input/"
cases=$HOME/RoboticArm-origin-master/docs/status/evidence/orin-g10-2012
cp "$cases/4a25856c93/frame.cdr" "$out/input/A"
cp "$cases/0dc66dcceb/frame.cdr" "$out/input/B"
chmod -R a-w "$out/input"
lib=$(ros2 pkg prefix uld_occ_observer)/lib
g++ -std=c++17 -O3 -I"$dir/../../../src/uld_occ_observer/include" -I/opt/ros/humble/include "$dir/../restore.cpp" \
  "$lib"/libuld_occ_observer_{io,core}.a -L/opt/ros/humble/lib/$(uname -m)-linux-gnu \
  -loctomap -loctomath -lcrypto -lyaml-cpp -o "$out/restore"
