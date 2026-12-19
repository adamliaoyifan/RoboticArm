#!/usr/bin/env bash
# Verify original R1948 only. Successful geometry checks never qualify motion.
set -eo pipefail
[[ $# == 6 && $1 == --plan && $3 == --maps && $4 == original && $5 == --out ]]
here=$(dirname "$(realpath "$0")")
plan=$(realpath "$2")
parent=${PROOT:?Provide a clean parent worktree}
base=${TROOT:?Provide a clean G7 base worktree}
out=$(realpath -m "$6")/$(git rev-parse HEAD)
mkdir -p "$out"
out=$(mktemp -d "$out/attempt-XXXXXX")
echo "$out"
exec >"$out/verify.log" 2>&1
trap 'status=$?; echo "$status" > "$out/exit"; (cd "$out"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)' EXIT
unset G7_UNDERLAY
export NODE_BIN=$(command -v node)
for tree in "$base" "$parent" "$PWD"; do
    git -C "$tree" rev-parse HEAD
    test -z "$(git -C "$tree" status --porcelain)"
    test -f "$tree/install/local_setup.bash"
done
[[ $(git -C "$base" rev-parse HEAD) == 6eb1597dac1d4d308f359afbedf1a6bcab349df7 ]]
(cd "$plan" && sha256sum --quiet -c PLAN.sha256)
(cd "$HOME" && sha256sum --quiet -c "$plan/INPUTS.sha256")
uname -a
uptime
"$NODE_BIN" -v
firefox --version
sample() (
    cd "$1"
    source "$here/env.sh" >&2
    python3 -Bu "$here/timing.py" "$2" "$3" >>"$out/times.jsonl"
)
for run in {0..5}; do sample "$base" T "$run"; done
bash "$here/unit.sh" "$out"
(
    source "$here/env.sh"
    python3 -Bu "$here/recording.py" "$out/record" >"$out/catalogs.jsonl"
    python3 -Bu "$here/browser.py" "$out/record" "$out/screenshots" >"$out/browser.jsonl"
)
for run in {0..5}; do
    if ((run%2)); then
        sample "$PWD" C "$run"
        sample "$parent" P "$run"
    else
        sample "$parent" P "$run"
        sample "$PWD" C "$run"
    fi
done
python3 "$here/score.py" "$out"
echo 'Geometry checks complete. Missing matched motion samples. Merge blocked.'
exit 2
