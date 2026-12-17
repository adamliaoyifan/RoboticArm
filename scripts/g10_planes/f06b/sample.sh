#!/usr/bin/env bash
# Mount the measured inputs only. The scorer runs outside this namespace.
set -eo pipefail
root=$1 out=$2 mode=$3
here=$(dirname "$(realpath "$0")")
source "$root/scripts/setup/env.sh"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
archive=$HOME/RoboticArm-origin-master/docs/status/evidence/orin-g10-2012
prescan=$HOME/robotarm_bags/g10-prescan-20261215-1759
mkdir "$out"
inputs=()
for case in A B; do
    key=4a25856c93
    if [[ $case == B ]]; then key=0dc66dcceb; fi
    for file in source.json volume.json states.bin active.bin evidence_sources.bin surface.json surface.cdr confirmation.json scene.cdr frame.cdr; do
        inputs+=(--ro-bind "$archive/$key/$file" "/input/$case/$file")
    done
done
date -Iseconds
uptime
bwrap --ro-bind /usr /usr --ro-bind /etc /etc --ro-bind /opt /opt --ro-bind /lib /lib --ro-bind /bin /bin \
    --tmpfs /home --tmpfs /tmp --dev /dev --proc /proc \
    --ro-bind "$root/install" "$root/install" --ro-bind "$here/exercise.py" /exercise.py \
    --ro-bind "$prescan/metadata.json" /input/metadata.json --ro-bind "$prescan/scene.yaml" /input/scene.yaml \
    --ro-bind "$root/src/luggage_planning/config/attachment_geometry.yaml" /input/attachment.yaml \
    "${inputs[@]}" --bind "$out" /work --chdir /work bash -ec '
        test ! -d "$HOME/RoboticArm-master"
        mkdir A B
        (cd A && taskset -c 2 python3 -u /exercise.py A "$1") & a=$!
        (cd B && taskset -c 3 python3 -u /exercise.py B "$1") & b=$!
        status=0
        wait "$a" || status=1
        wait "$b" || status=1
        exit "$status"' _ "$mode"
