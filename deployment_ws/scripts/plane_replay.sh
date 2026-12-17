#!/usr/bin/env bash
# Direct MCAP access. No DDS or launches.
set -eo pipefail
here=$(cd "$(dirname "$0")/plane_replay" && pwd)
repo=$(cd "$here/../../.." && pwd)
source "$repo/scripts/setup/env.sh"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [[ ${1:-} == --prescan-only ]]; then
    shift
    exec python3 "$here/prescan.py" "$@"
fi
# Cache only the offline extension. Publish a completed build atomically.
suffix=$(python3-config --extension-suffix)
key=$({ sha256sum "$here/voxel.cpp" "$here/build.sh"; g++ -dumpfullversion; dpkg-query -W pybind11-dev; } | sha256sum | cut -d' ' -f1)
build="${XDG_CACHE_HOME:-$HOME/.cache}/robotarm/plane-replay/$key"
if [[ ! -f "$build/_g10_voxel$suffix" ]]; then
    mkdir -p "$build"
    tmp=$(mktemp -d "$build/temp.XXXXXXXX")
    trap 'rm -f "$tmp/_g10_voxel$suffix"; rmdir "$tmp"' EXIT
    bash "$here/build.sh" "$tmp"
    mv "$tmp/_g10_voxel$suffix" "$build/"
fi
PYTHONPATH="$build:${PYTHONPATH:-}" python3 "$here/replay.py" "$@"
