#!/usr/bin/env bash
# Run installed code with no access to historical candidate lists or scoring fixtures.
set -eo pipefail
root=$1 out=$2 name=$3 job=$4
here=$(dirname "$(realpath "$0")")
source "$root/scripts/setup/env.sh"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
mkdir "$out/$name"
bwrap --ro-bind /usr /usr --ro-bind /etc /etc --ro-bind /opt /opt --ro-bind /lib /lib \
    --ro-bind /bin /bin --tmpfs /home --tmpfs /tmp --dev /dev --proc /proc \
    --ro-bind "$root/install" "$root/install" --ro-bind "$here" /code/f06a \
    --ro-bind "$here/../f03b/snapshot.py" /code/snapshot.py \
    --ro-bind "$here/../f05a/peak.py" /code/peak.py \
    --ro-bind "$out/input" /input --ro-bind "$out/restore" /restore \
    --bind "$out/$name" /work --chdir /work bash -ec '
        test ! -d "$HOME/RoboticArm-master"
        export PYTHONPATH="/code:$PYTHONPATH"
        case "$1" in
            live) taskset -c 2,3 python3 -u /code/f06a/replay.py ;;
            native) taskset -c 2,3 python3 -u /code/peak.py ;;
            perf|study)
                mkdir A B
                (cd A && taskset -c 2 python3 -u /code/f06a/bench.py "$1" A) & a=$!
                (cd B && taskset -c 3 python3 -u /code/f06a/bench.py "$1" B) & b=$!
                status=0
                wait "$a" || status=1
                wait "$b" || status=1
                exit "$status" ;;
            *) exit 2 ;;
        esac' _ "$job"
