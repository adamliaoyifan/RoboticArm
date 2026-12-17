#!/bin/bash
set -eo pipefail
source "$(dirname "$(realpath "$0")")/../r1948_common.bash"
out=$1
copy_r1948_inputs "$out/input"
chmod -R a-w "$out/input"
build_r1948_restore "$out/restore"
