#!/usr/bin/env bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
here=$repo/scripts/g7_placement_view/v4
[[ ${ROS_LOCALHOST_ONLY:?} == 1 && ${ROS_DOMAIN_ID:?} == 169 ]]
[[ $(git -C "${PROOT:?}" rev-parse HEAD) == "$parent" ]]
tree=$repo
if [[ $phase == rollback ]]; then tree=$PROOT; fi
mkdir "$out"
export OUT=$out PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
source "$tree/scripts/setup/env.sh" >/dev/null
review=$tree/deployment_ws/scripts
export PYTHONPATH="$tree/src/luggage_planning:$tree:$tree/scripts/g10_planes/f06c:$tree/src/luggage_planning/test:$tree/src/luggage_planning/scripts:$review:$review/orin_web_lite:$review/packing_review:$PYTHONPATH"
printf '{"phase":"%s","head":"%s","parent":"%s","domain":169,"capture":"synthetic_ports"}\n' \
    "$phase" "$(git -C "$tree" rev-parse HEAD)" "$parent" >"$out/manifest.json"
cd "$out"
printf 'round,request,ack_ns,dequeue_to_submit_ns\n' >timing.csv
printf '#!/bin/bash\ncd "$(dirname "$0")"\nsha256sum -c --quiet SHA256SUMS\n' > replay.sh
finish() {
    status=$?
    echo "$phase exit $status" > RESULT.md
    if [[ $phase == live || $phase == perf ]]; then
        echo "Standalone socket and capture checks use injected sensor ports and a counting solver. J+ continuous wall-time feed and scoring are not_evaluated." >> RESULT.md
    fi
    printf '{"case":"%s","exit":%s}\n' "$phase" "$status" >> cases.jsonl
    find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS
}
trap finish EXIT
exec >run.log 2>&1
run_tests() {
    python3 -m pytest -p no:cacheprovider -v "$@"
}
case "$phase" in
    unit) run_tests "$here/test_choices.py" -k 'not timing_probe' "$tree/scripts/g10_planes/f06c/test_session.py" "$tree/scripts/g10_planes/f06d/test_capture.py" ;;
    live) run_tests "$here/test_choices.py::test_latest_only" ;;
    rollback) run_tests "$tree/scripts/g10_planes/f06c/test_session.py::test_transitions_and_replay" ;;
    perf)
        run_tests "$here/test_choices.py::test_timing_probe"
        python3 - <<'PY'
import csv, json
from pathlib import Path
folder = Path('test_timing_probe')
events = [json.loads(line) for line in (folder/'arrival.jsonl').read_text().splitlines()]
starts = {e['request_id']:e['entered_ns'] for e in events if e['stage']=='confirmed'}
submits = {e['request_id']:e['steady_ns'] for e in events if e['stage']=='submitted'}
samples = []
with (folder/'ack.csv').open() as source, open('timing.csv', 'a') as target:
    for item in csv.DictReader(source):
        key = item['request']
        elapsed = submits[key]-starts[key]
        print(item['round'], key, item['ack_ns'], elapsed, sep=',', file=target)
        if item['round'] != '0':
            samples.append((int(item['ack_ns']), elapsed))
assert len(samples)==50
for values, limit in zip(zip(*samples), (100_000_000, 3_000_000_000)):
    ordered = sorted(values)
    print(dict(min_ns=ordered[0], p95_ns=ordered[47], max_ns=ordered[-1]))
    assert ordered[47] <= limit
assert max(row[1] for row in samples)<=20_000_000_000
PY
        ;;
    *) exit 64 ;;
esac
