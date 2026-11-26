"""Summarize the official ledger; preserve nested timing scopes separately."""
import collections
import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def union(intervals):
    end = float('-inf')
    total = 0.
    for lo, hi in sorted(intervals):
        assert hi >= lo
        total += max(0., hi-max(lo, end))
        end = max(end, hi)
    return total


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--audit-root', type=Path, default=ROOT/'evaluation/audits')
parser.add_argument('cases', nargs='+')
args = parser.parse_args()
for case in args.cases:
    audit = args.audit_root/case
    path = audit/'timing.json'
    data = json.loads(path.read_text())
    assert data['coverage'] == 'complete'
    rows = []
    for line in (audit/'boxes/boxes.jsonl').read_text().splitlines():
        box = json.loads(line)
        intervals = collections.defaultdict(list)
        for prep in box['preparations']:
            for item in prep['intervals']:
                intervals[item['scope']+':'+item['stage']].append(
                    (item['start_host_s'], item['end_host_s']))
        executions = [e for e in data['execution']
                      if e['directory'] in box['execution_directories']]
        motions = []
        stages = []
        for execution in executions:
            for motion in execution['motions']:
                motions.append(dict(stage=motion['stage'],
                                    planned_s=motion['planned_duration_s'],
                                    action_host_s=motion.get('actual_host_s'),
                                    accepted=motion.get('accepted')))
            stages.extend(execution['stages'])
        native = collections.defaultdict(list)
        reasons = collections.Counter()
        for boundary in data['native_boundaries']:
            lo = boundary['start_monotonic_ns']/1e9
            if box['begin'] <= lo <= box['end']:
                # Caller cancellation can close accounting without a native
                # response. Keep that duration distinct from native completion.
                end = boundary.get('end_monotonic_ns')
                kind = boundary['kind']
                if end is None:
                    end = boundary['caller_end_monotonic_ns']
                    kind += ':caller_only'
                native[kind].append((lo, end/1e9))
                reasons[kind+':'+str(boundary.get('reason', boundary.get('caller_reason')))] += 1
        rows.append(dict(index=box['index'], status=box['status'], placed=box['placed'],
                         measured_dimensions=box.get('measured_dimensions'),
                         cycle_host_s=box['cycle_host_s'], driver_stages=box['stages'],
                         unassigned_host_s=box['unassigned_host_s'],
                         preparation_stage_union_s={k:union(v) for k,v in intervals.items()},
                         native_call_union_s={k:union(v) for k,v in native.items()},
                         native_reasons=dict(reasons), execution_stages=stages, motions=motions))
    result = dict(case=case, timing_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                  note='Nested scopes overlap. Do not add native, preparation, motion and enclosing driver times.',
                  boxes=rows)
    (ROOT/'analysis'/f'{case}_cycles.json').write_text(json.dumps(result, indent=2)+'\n')
    print(case, [(b['index'], b['placed'], round(b['cycle_host_s'],3)) for b in rows])
