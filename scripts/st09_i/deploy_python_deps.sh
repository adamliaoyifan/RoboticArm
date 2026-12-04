#!/usr/bin/env bash
# Historical ST09 CLI compatibility. New deployments use scripts/dependencies/.
set -euo pipefail
exec bash "$(dirname -- "${BASH_SOURCE[0]}")/../dependencies/deploy_python_deps.sh" --legacy-layout "$@"
