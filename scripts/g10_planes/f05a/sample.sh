#!/bin/bash
set -eo pipefail
dir=$(dirname "$(realpath "$0")")
workspace=$1
out=$2
job=$3
name=$4
mkdir "$out/$name"
source "$workspace/scripts/setup/env.sh"
mounts=()
if [[ -n ${G6_OVERLAY:-} ]]; then
  source "$G6_OVERLAY/install/local_setup.bash"
  mounts+=(--ro-bind "$G6_OVERLAY/install" "$G6_OVERLAY/install")
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
bwrap --ro-bind /usr /usr --ro-bind /etc /etc --ro-bind /opt /opt --ro-bind /lib /lib --ro-bind /bin /bin --tmpfs /home --tmpfs /tmp --dev /dev --proc /proc \
  --ro-bind "$workspace/install" "$workspace/install" "${mounts[@]}" \
  --ro-bind "$dir" /code/f05a --ro-bind "$dir/../f03b/snapshot.py" /code/snapshot.py \
  --ro-bind "$out/input" /input --ro-bind "$out/restore" /restore \
  --bind "$out/$name" /work --chdir /work \
  bash -ec 'test ! -r "$HOME/RoboticArm-master/docs/status/evidence/g10-planes-g6/plan-v3/heights.json"
    test ! -d "$HOME/robotarm_bags"
    timer=(); if [[ -x /usr/bin/time ]]; then timer=(/usr/bin/time -v -o time.txt); fi
    "${timer[@]}" taskset -c 2,3 env PYTHONPATH="/code:$PYTHONPATH" python3 -u "/code/f05a/$1.py"' _ "$job"
