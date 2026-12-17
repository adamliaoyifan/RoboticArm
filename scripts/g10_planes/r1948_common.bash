copy_r1948_inputs() {
    local dest=$1
    local frames=$HOME/RoboticArm-origin-master/docs/status/evidence/orin-g10-2012
    mkdir "$dest"
    cp "$HOME"/robotarm_bags/g10-prescan-20261215-1759/{geometry.yaml,observer.yaml,metadata.json,map.checkpoint} "$dest/"
    cp "$frames/4a25856c93/frame.cdr" "$dest/A"
    cp "$frames/0dc66dcceb/frame.cdr" "$dest/B"
}

build_r1948_restore() {
    local dir lib
    dir=$(dirname "$(realpath "${BASH_SOURCE[0]}")")
    lib=$(ros2 pkg prefix uld_occ_observer)/lib
    g++ -std=c++17 -O3 -I"$dir/../../src/uld_occ_observer/include" -I/opt/ros/humble/include "$dir/restore.cpp" \
        "$lib"/libuld_occ_observer_{io,core}.a -L/opt/ros/humble/lib/$(uname -m)-linux-gnu \
        -loctomap -loctomath -lcrypto -lyaml-cpp -o "$1"
}
