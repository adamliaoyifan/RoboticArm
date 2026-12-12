#!/usr/bin/env bash
set -euo pipefail
recorder="$(dirname "$0")/record.sh"
if [[ ${1:-} == --attach ]]; then
  shift
  exec "$recorder" continuous "$@"
fi
exec "$recorder" site "$@"
