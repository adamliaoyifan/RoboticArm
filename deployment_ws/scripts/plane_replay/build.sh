#!/usr/bin/env bash
set -eu
here=$(cd "$(dirname "$0")" && pwd)
dest=${1:?output directory required}
mkdir -p "$dest"
so="$dest/_g10_voxel$(python3-config --extension-suffix)"
# The launcher expects a cache entry. Keep it linked to the installed binary.
ln -s "$(python3 -c 'from luggage_mapping.lidar_surface import _g10_voxel; print(_g10_voxel.__file__)')" "$so"
