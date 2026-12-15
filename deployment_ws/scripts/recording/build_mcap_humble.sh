#!/usr/bin/env bash
# Build a recorder-only overlay. No changes to /opt/ros or the shell profile.
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
set -u
version=0.15.17
dest="$here/../../build/mcap-humble-$version"
work=$(mktemp -d)
echo "MCAP build directory $work"
archive="$work/rosbag2.tar.gz"
if [[ -n ${1:-} ]]; then
  archive=$1
else
  curl --fail --location --retry 2 -o "$archive" \
    "https://codeload.github.com/ros2/rosbag2/tar.gz/refs/tags/$version"
fi
echo "63745f1911de590f702caf41aa10f9808cd45d777ec8078df59a3a491a9602db  $archive" | sha256sum --check
tar -C "$work" -xzf "$archive" "rosbag2-$version/rosbag2_storage_mcap"
src="$work/rosbag2-$version/rosbag2_storage_mcap"
patch -d "$src" -p1 < "$here/action-feedback.patch"
cmake -S "$src" -B "$work/build" -DBUILD_TESTING=OFF -DCMAKE_INSTALL_PREFIX="$dest"
cmake --build "$work/build" --parallel 2
cmake --install "$work/build"
