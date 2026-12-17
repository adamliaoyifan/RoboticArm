#!/bin/bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
root=$(realpath "$1")
bash "$here/../f05a/prepare.sh" "$root"
cd "$root"
sha256sum input/* > inputs.sha256
PYTHONPATH="$here/../f03b:$PYTHONPATH" python3 -B "$here/archive.py" "$here/../../../src/luggage_planning/config/attachment_geometry.yaml"
sha256sum -c --quiet inputs.sha256
