#!/usr/bin/env bash
# Verification uses the installed workspace. Do not inherit another workspace's Python packages.
set -eo pipefail
cd "$(dirname "$0")/../.."
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1
export G6_NODE="$(command -v node || true)"
source scripts/setup/env.sh
exec python3 -B scripts/g10_planes/verify.py "$@"
