#!/usr/bin/env bash
set -eo pipefail
[[ $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2
parent=$4
out=$(realpath -m "$6")
mkdir "$out"
root=$(pwd)
dir=$root/scripts/g10_planes/f05a
base=${G6_PARENT_ROOT:?}
[[ $(git -C "$base" rev-parse HEAD) == "$parent" ]]
if [[ ${G6_REHEARSAL:-0} != 1 ]]; then
  [[ $(git rev-parse HEAD^) == "$parent" && -z $(git status --porcelain) ]]
fi
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
git rev-parse HEAD > "$out/manifest"
git status --porcelain >> "$out/manifest"
sha256sum "$G6_PLAN/PLAN.sha256" >> "$out/manifest"
exec > >(tee "$out/log") 2>&1
trap 'status=$?; echo "$phase exit $status" > "$out/RESULT.md"; (cd "$out"; find . -type f ! -name SHA256SUMS ! -name log -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)' EXIT
if [[ $phase == unit ]]; then
  export PYTHONPATH="$dir/../f03b:$root/src/luggage_mapping/test:$PYTHONPATH"
  python3 -m pytest -q "$dir/test_replay.py" src/luggage_packing/test/test_placement_query.py::test_four_directed_headings_survive_identical_footprints_and_pool_limits
  exit
fi
bash "$dir/prepare.sh" "$out"
printf 'set -e\ncd "%s"\n' "$out" > "$out/replay.sh"
sample() {
  local workspace=$1 job=$2 name=$3
  env -i HOME="$HOME" PATH=/usr/bin:/bin bash "$dir/sample.sh" "$workspace" "$out" "$job" "$name"
  printf 'python3 "%s/score.py" "%s" "%s"\n' "$dir" "$name" "$job" >> "$out/replay.sh"
}
case "$phase" in
  live)
    sample "$root" replay candidate
    sample "$root" replay repeat
    for product in result.json A.npz B.npz; do cmp "$out"/{candidate,repeat}/"$product"; done
    python3 "$dir/sections.py" "$out/candidate" ;;
  rollback)
    sample "$root" peak candidate
    sample "$base" peak parent
    for name in A B; do
      cmp <(gzip -dc "$out/candidate/$name.csv.gz") <(gzip -dc "$out/parent/$name.csv.gz")
    done ;;
  perf)
    sample "${G6_BASE_ROOT:?}" peak baseline
    for round in cold warm 1 2 3 4 5; do
      uptime
      if [[ $round == 2 || $round == 4 ]]; then
        sample "$root" replay C$round
        sample "$base" peak P$round
      else
        sample "$base" peak P$round
        sample "$root" replay C$round
      fi
    done
    printf 'python3 "%s/perf.py"\n' "$dir" >> "$out/replay.sh" ;;
  *) exit 2 ;;
esac
bash "$out/replay.sh" placement
