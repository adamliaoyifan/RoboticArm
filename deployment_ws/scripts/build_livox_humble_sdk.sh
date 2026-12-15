#!/usr/bin/env bash
# Rebuild only the Linux shared SDK for the existing Humble driver overlay.
set -euo pipefail
deploy="$(cd "$(dirname "$0")/.." && pwd)"
ws="${LIVOX_WS:-$deploy/livox_ws}"
sdk="$ws/Livox-SDK2"
prefix="${LIVOX_SDK_PREFIX:-$ws/sdk_prefix}"
# Stay below the Orin ephemeral range. SDK discovery and the debug command
# must both use the same host port. Normal cloud and IMU ports are unchanged.
port="${LIVOX_DEBUG_PORT:-26632}"
[[ $port =~ ^[1-9][0-9]{3,4}$ ]] && ((port >= 1024 && port <= 65535)) || exit 2
stage="$(mktemp -d "$ws/sdk-humble.XXXXXX")"
echo "SDK staging: $stage"
mkdir "$stage/src"
cp -a "$sdk"/{3rdparty,include,sdk_core,samples,CMakeLists.txt} "$stage/src/"
header="$stage/src/sdk_core/comm/define.h"
grep -q 'kHostDebugPointCloudPort = 44332;' "$header" || {
  echo 'Unexpected SDK debug port declaration' >&2
  exit 1
}
sed -i "s/kHostDebugPointCloudPort = 44332;/kHostDebugPointCloudPort = $port;/" "$header"
# ROS links the system spdlog. Keep SDK C++ internals (including its bundled
# spdlog registry and destructors) local, leaving the public C ABI exported.
echo '{ local: _Z*; };' > "$stage/sdk.map"
cmake -S "$stage/src" -B "$stage/build" -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_BUILD_TYPE=Release \
  "-DCMAKE_SHARED_LINKER_FLAGS=-Wl,--version-script=$stage/sdk.map"
cmake --build "$stage/build" --target livox_lidar_sdk_shared -j"${LIVOX_JOBS:-6}"
lib=liblivox_lidar_sdk_shared.so
candidate="$stage/build/sdk_core/$lib"
nm -D --defined-only "$candidate" > "$stage/exports"
grep -q ' T LivoxLidarSdkInit$' "$stage/exports"
if grep -q 'spdlog' "$stage/exports"; then exit 1; fi
target="$prefix/lib/$lib"
cp -p "$target" "$stage/original.so"
install -m 755 "$candidate" "$stage/new.so"
mv -f "$stage/new.so" "$target"
echo "Installed $target (backup $stage/original.so)"
