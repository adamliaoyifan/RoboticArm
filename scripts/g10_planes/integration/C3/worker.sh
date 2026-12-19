#!/usr/bin/env bash
set -eo pipefail
tree=$1 input=$2 executable=$3 output=$4
here=$(dirname "$(realpath "$0")")
code="$tree/scripts/g10_planes"
cd "$tree"
source scripts/setup/env.sh
mkdir "$output"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export R1948_RESTORE_TIMING=/work/native_ns
bwrap --ro-bind /usr /usr --ro-bind /etc /etc --ro-bind /opt /opt --ro-bind /lib /lib \
    --ro-bind /bin /bin --tmpfs /home --tmpfs /tmp --dev /dev --proc /proc \
    --ro-bind "$tree/install" "$tree/install" --ro-bind "$code/f06a" /code/f06a \
    --ro-bind "$here/bench.py" /code/bench.py --ro-bind "$code/f03b/snapshot.py" /code/snapshot.py \
    --ro-bind "$input" /input --ro-bind "$executable" /restore \
    --bind "$output" /work --chdir /work \
    --setenv PYTHONPATH "/code:/code/f06a:$PYTHONPATH" taskset -c 2 python3 -B /code/bench.py
