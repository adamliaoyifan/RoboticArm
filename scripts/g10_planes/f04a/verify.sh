#!/bin/bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2
parent=$4
out=$(realpath -m "$6")
[[ $(git rev-parse HEAD^) == "$parent" && -z $(git status --porcelain) ]]
scripts=$PWD/scripts/g10_planes/f04a
mkdir "$out"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
{
    date -Is
    git rev-parse HEAD HEAD^
    sha256sum "$G6_PLAN/PLAN.sha256"
    uname -a
    uptime
} >"$out/manifest"
exec > >(tee "$out/run.log") 2>&1
case $phase in
    unit)
        python3 -m pytest -q src/luggage_packing/test/test_height_envelope.py
        ;;
    live|rollback)
        if [[ $phase == rollback ]]; then
            cd "${G6_PARENT_ROOT:?}"
            [[ $(git rev-parse HEAD) == "$parent" ]]
            mkdir "$out/native"
            env -i HOME="$HOME" PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
                PYTHONDONTWRITEBYTECODE=1 bash -eo pipefail -c '
                    source install/setup.bash
                    python3 -c "import luggage_packing; print(luggage_packing.__file__)"
                    bash "$1/native.sh" "$2/native"
                    python3 "$1/check.py" rollback "$2/native" "$2"
                ' rollback "$scripts" "$out"
            date -Is >>"$out/manifest"
            exit 0
        fi
        python3 -c "import luggage_packing; print(luggage_packing.__file__)"
        mkdir "$out/native"
        bash "$scripts/native.sh" "$out/native"
        python3 "$scripts/check.py" "$phase" "$out/native" "$out"
        ;;
    perf)
        taskset -c 2,3 python3 "$scripts/check.py" perf "$out/../live/native" "$out"
        ;;
    *) exit 2 ;;
esac
date -Is >>"$out/manifest"
