#!/bin/bash
set -eo pipefail
out=$1
scripts=$PWD/scripts/g10_planes
observer=$(ros2 pkg prefix uld_occ_observer)/lib
reference=$HOME/robotarm_bags/g10-prescan-20261215-1759
cases=$HOME/RoboticArm-origin-master/docs/status/evidence/orin-g10-2012
g++ -std=c++17 -O3 -Isrc/uld_occ_observer/include -I/opt/ros/humble/include \
    "$scripts/restore.cpp" "$observer/libuld_occ_observer_io.a" "$observer/libuld_occ_observer_core.a" \
    -L/opt/ros/humble/lib/"$(uname -m)"-linux-gnu -loctomap -loctomath -lcrypto -lyaml-cpp -o "$out/restore"
cd "$out"
./restore "$reference" >identity.yaml
python3 -u "$scripts/query.py" "$reference" "$cases" >query.log
