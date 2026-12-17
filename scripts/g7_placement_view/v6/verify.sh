#!/usr/bin/env bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
cd "$repo"
here="$repo/scripts/g7_placement_view/v6"
[[ $ROS_LOCALHOST_ONLY == 1 && $ROS_DOMAIN_ID == 169 ]]
[[ "$(git rev-parse HEAD^)" == "$parent" && "$(git -C "$PROOT" rev-parse HEAD)" == "$parent" ]]
for tree in "$repo" "$PROOT" "$TROOT"; do test -z "$(git -C "$tree" status --porcelain)"; done
mkdir "$out"
echo "case,box,choice,state,seconds" >"$out/timing.csv"
touch "$out/cases.jsonl"
printf '{"phase":"%s","head":"%s","parent":"%s","domain":169,"seed":7,"dirty":false}\n' "$phase" "$(git rev-parse HEAD)" "$parent" >"$out/manifest.json"
cat >"$out/replay.sh" <<'SH'
set -eo pipefail
cd "$(dirname "$0")"
sha256sum -c --quiet SHA256SUMS
for run in pair-*; do
    if [[ -d "$run" ]]; then python3 score_view.py "$run"; fi
done
SH
cp "$here/score_view.py" "$out"
finish(){
    rc=$?
    printf '%s exit %d\nField and independent cgroup peak memory not_evaluated\n' "$phase" "$rc" > "$out/RESULT.md"
    (cd "$out"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)
}
trap finish EXIT
exec >"$out/log" 2>&1
pair(){
    bash "$here/chain.sh" "$out/pair-$1"
    python3 "$here/score_view.py" "$out/pair-$1" | sed "s/^/$1,/" >>"$out/timing.csv"
    printf '{"pair":"%s","result":"passed"}\n' "$1" >> "$out/cases.jsonl"
}
case $phase in
    unit)
        python3 -B -m pytest -q "$here/test_score.py"
        for card in v1 v2 v3 v4 v5; do
            bash "scripts/g7_placement_view/$card/verify.sh" --phase unit --parent "$parent" --out "$out/$card"
        done ;;
    live) pair live ;;
    perf) pair warm; for i in 1 2 3 4 5; do pair "$i"; done ;;
    rollback) (cd "$PROOT"; bash scripts/g10_planes/f06g/chain.sh "$out/parent"
        python3 scripts/g10_planes/f06g/score.py "$out/parent") ;;
    *) exit 2 ;;
esac
