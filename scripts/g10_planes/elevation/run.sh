#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
root=$(realpath "$1")
output=$(realpath -m "$2")
fixed="$root/d47-audit-20261217-2340/run1/fixed.jsonl"
echo "ecb775d8ca97ac2b5cd745c6b48ca43af9cc584850cf443382a8b6c88833c8d8  $fixed" | sha256sum --check -
python3 build.py "$root" "$output"
for mode in strict joint; do
  python3 probe.py "$output/$mode.npz" "$fixed" "$output/$mode.csv"
done
python3 plot.py "$output"
