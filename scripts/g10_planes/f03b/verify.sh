#!/usr/bin/env bash
set -eo pipefail
[[ $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2
parent=$4
out=$(realpath -m "$6")
mkdir "$out"
root=$(pwd)
dir=$root/scripts/g10_planes/f03b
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
trap 'status=$?; echo "$phase exit $status" > "$out/RESULT.md"; (cd "$out"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)' EXIT
if [[ $phase == unit ]]; then
  python3 -m pytest -q src/luggage_mapping/test/test_plane_hypothesis.py
  exit
fi
archive=$HOME/robotarm_bags/g10-prescan-20261215-1759
(cd "$archive"; sha256sum -c --quiet SHA256SUMS)
mkdir "$out/input"
cp "$archive"/{geometry.yaml,observer.yaml,metadata.json,map.checkpoint} "$out/input/"
chmod -R a-w "$out/input"
lib=$(ros2 pkg prefix uld_occ_observer)/lib
g++ -std=c++17 -O3 -Isrc/uld_occ_observer/include -I/opt/ros/humble/include "$dir/../restore.cpp" \
  "$lib"/libuld_occ_observer_{io,core}.a -L/opt/ros/humble/lib/$(uname -m)-linux-gnu \
  -loctomap -loctomath -lcrypto -lyaml-cpp -o "$out/restore"
run_sample() {
  local name=$1 repeats=$2 workspace=$root
  if [[ $repeats == 0 ]]; then workspace=$base; fi
  mkdir "$out/$name"
  (cd "$out/$name"
   env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
    bash -ec 'if [[ $1 == 1 ]]; then source "$2/scripts/setup/env.sh"; fi
       source "$3/scripts/setup/env.sh"
       python3 -c "import luggage_mapping; print(luggage_mapping.__file__)"
       mounts=()
       if [[ $1 == 1 && $2 != "$3" ]]; then mounts+=(--ro-bind "$2/install" "$2/install"); fi
       bwrap --ro-bind /usr /usr --ro-bind /etc /etc --ro-bind /opt /opt --ro-bind /lib /lib --ro-bind /bin /bin --tmpfs /home --tmpfs /tmp --dev /dev --proc /proc \
         --ro-bind "$3/install" "$3/install" "${mounts[@]}" \
         --ro-bind "$4/snapshot.py" /snapshot.py --ro-bind "$5/input" /input \
         --ro-bind "$5/restore" /restore --bind "$PWD" /work --chdir /work \
         bash -ec "test ! -r $HOME/RoboticArm-master/docs/status/evidence/g10-planes-g6/plan-v3/heights.json; taskset -c 2,3 python3 /snapshot.py /input /restore $6"' \
       _ "${G6_REHEARSAL:-0}" "$base" "$workspace" "$dir" "$out" "$repeats")
}
cd "$out"
case "$phase" in
  live) run_sample candidate 1; run_sample repeat 1 ;;
  rollback) run_sample candidate 1; run_sample parent 0 ;;
  perf)
    for round in cold warm 1 2 3 4 5; do
      uptime
      if [[ $round == 2 || $round == 4 ]]; then
        run_sample C$round 30; run_sample P$round 0
      else
        run_sample P$round 0; run_sample C$round 30
      fi
    done ;;
  *) exit 2 ;;
esac
printf 'set -e\ncd "%s"\npython3 "%s/score.py" "%s" "%s"\n' "$out" "$dir" "$phase" "$HOME/RoboticArm-master/docs/status/evidence/g10-planes-g6/plan-v3" > replay.sh
bash replay.sh plane
