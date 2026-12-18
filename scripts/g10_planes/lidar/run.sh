#!/usr/bin/env bash
set -eo pipefail
[[ $# == 3 ]] || { echo "usage: $0 EVIDENCE_ROOT BAG_ROOT NEW_OUTPUT" >&2; exit 2; }
here=$(dirname "$(realpath "$0")")
root=$(realpath "$here/../../..")
archive=$(realpath "$1")
bags=$(realpath "$2")
mkdir "$3"
cd "$3"
echo "$PWD"
exec >run.log 2>&1
trap 'echo $? >exit' EXIT
export PYTHONDONTWRITEBYTECODE=1 PYTHONOPTIMIZE=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$here:$here/../elevation:${PYTHONPATH:-}"
export R6="$archive/g10-planes-g6/v3"
export E="$archive/g7-prescan/lidar-only-20261218-0822"
export D="$archive/g7-prescan/d47-audit-20261217-2340"
export BAG="$bags/all_topics_20261215_175024"
cfg="$bags/g10-prescan-20261215-1759"
git -C "$root" rev-parse HEAD
git -C "$root" status --short
(cd "$archive"; sha256sum -c "$here/archive.sha256")
(cd "$bags"; sha256sum -c "$here/bags.sha256")
awk -F, 'NR>1 {print $1,$2}' "$R6/p3-red/red.csv" >red.txt
python3 "$here/targets.py"
lib="$root/install/uld_occ_observer/lib"
compile() {
    g++ -std=c++17 -O3 -I"$root/src/uld_occ_observer/include" -I/opt/ros/humble/include \
        "$here/replay.cpp" "$lib/libuld_occ_observer_io.a" "$lib/libuld_occ_observer_core.a" \
        -L"/opt/ros/humble/lib/$(g++ -dumpmachine)" -loctomap -loctomath -lcrypto -lyaml-cpp "$@"
}
compile -o native_replay
compile -DTRACE_P3 -fno-access-control -o trace_replay
pids=()
for profile in base10 rec20 native bounded; do
    program=./native_replay
    if [[ $profile == bounded ]]; then program=./trace_replay; fi
    "$program" "$cfg" "$R6/F03A/cold/clouds.bin" "$profile" >"$profile.log" 2>&1 &
    pids+=($!)
done
failed=0
for pid in "${pids[@]}"; do wait "$pid" || failed=1; done
if ((failed)); then echo "Replay failed, see individual profile logs"; exit 1; fi
cmp base10.u8 "$E/range.u8"
cmp native.u8 bounded.u8
for step in extract spatial lines refplane line-check grid classify figure verify;do
    python3 "$here/$step.py" >"$step.log" 2>&1
done
sha256sum *.csv *.u8 *.states overlay.png > SHA256SUMS
