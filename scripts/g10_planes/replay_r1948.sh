#!/usr/bin/env bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
repo=$(realpath "$here/../..")
source "$here/r1948_common.bash"

usage() {
    echo "Usage: $0 [--bundle DIR] [--output-root DIR] [--prepare-only]"
    echo "Default input: Orin R1948 archives. A bundle contains input/ and reference/."
    echo "Each invocation creates a new run. --prepare-only copies and verifies data without ROS."
}

bundle=
output_root="$repo/docs/status/evidence/g7-r1948"
prepare_only=false
while (( $# )); do
    case "$1" in
        --help|-h) usage; exit 0 ;;
        --bundle|--output-root)
            if [[ -z ${2:-} || $2 == -* ]]; then usage >&2; exit 2; fi
            if [[ $1 == --bundle ]]; then
                bundle=$(realpath -m "$2")
            else
                output_root=$(realpath -m "$2")
            fi
            shift 2 ;;
        --prepare-only) prepare_only=true; shift ;;
        *) usage >&2; exit 2 ;;
    esac
done

mkdir -p "$output_root"
out=$(mktemp -d "$output_root/r1948-$(date +%Y%m%d-%H%M%S)-XXXXXX")
echo "Run: $out"
trap 'echo $? > "$out/exit"' EXIT

stage_inputs() {
    local archive name
    git rev-parse HEAD | tee "$out/revision"
    git status --short > "$out/git-status.txt"
    date -Is
    cp "$here/r1948.sha256" "$out/inputs.sha256"

    if [[ -z $bundle ]]; then
        archive=$HOME/RoboticArm-master/docs/status/evidence/g10-planes-g6/v3
        copy_r1948_inputs "$out/input"
        cp src/luggage_planning/config/attachment_geometry.yaml "$out/input/attachment.yaml"
        cp "$archive/p3-red/paired.csv" "$out/input/"
    fi
    while read -r _ name; do
        if [[ -n $bundle ]]; then
            install -D -m 0444 "$bundle/$name" "$out/$name"
        elif [[ $name == reference/* ]]; then
            install -D -m 0444 "$archive/${name#reference/}" "$out/$name"
        fi
    done < "$out/inputs.sha256"
    (cd "$out"; sha256sum -c inputs.sha256)
    chmod -R a-w "$out/input" "$out/reference"
}

replay() {
    local module file
    unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PYTHONOPTIMIZE
    export ROS_DISTRO=humble ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    source scripts/setup/env.sh
    if [[ ! -f install/local_setup.bash ]]; then
        echo "Build this checkout first. See scripts/g10_planes/README.md." >&2
        exit 1
    fi
    for module in plane_windows plane_study; do
        file=luggage_planning/placement_prior/$module.py
        if ! cmp "src/luggage_planning/$file" "install/luggage_planning/local/lib/python3.10/dist-packages/$file"; then
            echo "Rebuild luggage_planning before replaying this checkout." >&2
            exit 1
        fi
    done
    build_r1948_restore "$out/restore"
    env -i HOME="$HOME" PATH=/usr/bin:/bin bash "$here/f06a/worker.sh" "$repo" "$out" candidate live
    python3 "$here/f06a/score.py" "$out/candidate" "$out/reference"
    (cd "$out"; sha256sum --quiet -c inputs.sha256)
    python3 "$here/f06a/render_p3.py" "$out/candidate"
    cat "$out/candidate/comparison.csv"
    echo "Offline geometry only. No trajectory or execution approval."
}

(
    cd "$repo"
    stage_inputs
    if $prepare_only; then
        echo "Verified bundle: $out"
    else
        replay
    fi
) 2>&1 | tee "$out/run.log"
