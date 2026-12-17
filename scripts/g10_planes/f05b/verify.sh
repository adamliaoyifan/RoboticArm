#!/bin/bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2
out=$(realpath -m "$6")
[[ $(git rev-parse HEAD^) == "$4" && -z $(git status --porcelain) ]]
[[ $(git -C "${G6_PARENT_ROOT:?}" rev-parse HEAD) == "$4" ]]
scripts=$PWD/scripts/g10_planes/f05b
mkdir "$out"
exec > >(tee "$out/run.log") 2>&1
date -Is
git rev-parse HEAD HEAD^
sha256sum "$G6_PLAN/PLAN.sha256"
uname -a
uptime
run() {
    local tree=$1
    shift
    env -i HOME="$HOME" PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
        PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_LOCALHOST_ONLY=1 \
        bash -eo pipefail -c '
            cd "$1"
            shift
            source install/setup.bash
            export PYTHONPATH=$PWD/src/luggage_planning/test:$PYTHONPATH
            python3 -c "import luggage_planning as p,os,sys; print(p.__file__,file=sys.stderr); assert p.__file__.startswith(os.getcwd()+\"/install/\")"
            exec "$@"
        ' scene "$tree" "$@"
}
case $phase in
    unit)
        run "$PWD" python3 -m pytest -q src/luggage_planning/test/test_placement_prior_{volume,snapshot}.py
        ;;
    live)
        run "$PWD" python3 "$scripts/build.py" "$out" live
        run "$PWD" python3 "$scripts/score.py" "$out"
        run "$PWD" python3 "$HOME/RoboticArm-master/docs/status/evidence/g10-planes-g6/plan-v2/verify_bound.py"
        ;;
    perf)
        for i in cold warm 1 2 3 4 5; do
            mkdir "$out/$i"
            order="P C"
            if [[ $i == 2 || $i == 4 ]]; then order="C P"; fi
            for k in $order; do
                tree=$PWD
                if [[ $k == P ]]; then tree=$G6_PARENT_ROOT; fi
                run "$tree" taskset -c 2,3 python3 "$scripts/small.py" > "$out/$i/$k.json"
            done
            run "$PWD" taskset -c 2,3 python3 "$scripts/build.py" "$out/$i" perf
        done
        run "$PWD" python3 "$scripts/perf.py" "$out"
        ;;
    rollback)
        run "$G6_PARENT_ROOT" python3 "$scripts/build.py" "$out" rollback
        run "$G6_PARENT_ROOT" python3 "$scripts/small.py"
        ;;
    *) exit 2 ;;
esac
date -Is
