#!/bin/bash
# Build the pinned training code outside either repository.
set -eu
repo=$1
out=$2
revision=b8c7074d234989e4f0dec926460ff21562f42b57
mkdir -p "$out"
src=$(mktemp -d)
git -C "$repo" archive "$revision" training/packing_rl_parallel/topk | tar -x -C "$src" --strip-components=2
cat >"$src/pyproject.toml" <<'PYPROJECT'
[build-system]
requires = ["setuptools==81.0.0"]
build-backend = "setuptools.build_meta"
[project]
name = "packing-topk-external"
version = "0.0+b8c7074d"
[tool.setuptools.packages.find]
include = ["topk*"]
PYPROJECT
uv build "$src" --offline --wheel --no-build-isolation --python "$3" --out-dir "$out"
