"""Read-only replay of independently captured native target requests.

Run from repository root after sourcing the G7 ROS install and putting current
src/luggage_planning first on PYTHONPATH. No ROS node or simulator is started.
"""
from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import time

from luggage_msgs.srv import CheckGraspLocalPaths
from rclpy.serialization import deserialize_message

from luggage_planning.joint_operation.target_geometry_prefilter import prefilter_place_targets


ROOT = Path(__file__).resolve().parents[6]
OUT = Path(__file__).resolve().parent
INDEX = ROOT / 'docs/status/evidence/placement_feasibility/20261127/input_index.json'
ATLAS = INDEX.with_name('target_analysis.json')


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def main():
    cases = json.loads(INDEX.read_text())['cases']
    hints = {row['request']: row for row in json.loads(ATLAS.read_text())['rows']}
    rows = []
    started = time.time()
    for case in cases:
        if case['kind'] != 'local':
            continue
        raw = gzip.decompress(Path(case['request']).read_bytes())
        output = gzip.decompress(Path(case['response']).read_bytes())
        assert digest(raw) == case['request_sha256']
        assert digest(output) == case['response_sha256']
        query = deserialize_message(raw, CheckGraspLocalPaths.Request)
        response = deserialize_message(output, CheckGraspLocalPaths.Response)
        for key in ('request_id', 'snapshot_id', 'model_sha256'):
            assert getattr(query, key) == getattr(response, key)
        before = time.perf_counter_ns()
        verdict = prefilter_place_targets(query)
        elapsed = (time.perf_counter_ns() - before) / 1e9
        expected_negative = case['case'] in ('seed0', 'seed2') and not case['control']
        native_positive = response.complete and response.reason == 'LOCAL_PATHS_VALID'
        atlas = hints.get(case['request'])
        rows.append(dict(case=case['case'], request=case['request'], response=case['response'],
            request_sha256=digest(raw), response_sha256=digest(output),
            request_id=query.request_id, snapshot_id=query.snapshot_id, model_sha256=query.model_sha256,
            expected_terminal_negative=expected_negative, native_positive=native_positive,
            native_reason=response.reason, rejected=verdict.rejected,
            release_overlap=any(w.phase == 'place_release' for w in verdict.collisions),
            atlas_release_reason=atlas['release_atlas']['reason'] if atlas else None,
            atlas_entry_reason=atlas['entry_atlas']['reason'] if atlas else None,
            elapsed_s=elapsed, **verdict.record()))
    negatives = [row for row in rows if row['expected_terminal_negative']]
    positives = [row for row in rows if row['native_positive']]
    times = sorted(row['elapsed_s'] for row in rows)
    summary = dict(
        revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
        dirty_count=len(subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True).splitlines()),
        index_sha256=digest(INDEX.read_bytes()), atlas_analysis_sha256=digest(ATLAS.read_bytes()),
        start_unix_s=started, end_unix_s=time.time(), workload_count=len(rows),
        archived_release_negatives=len(negatives),
        rejected_release_negatives=sum(row['rejected'] and row['release_overlap'] for row in negatives),
        native_legal_controls=len(positives), legal_control_false_rejections=sum(row['rejected'] for row in positives),
        archived_native_reason_counts=dict(Counter(row['native_reason'] for row in rows)),
        terminal_atlas_release_counts=dict(Counter(row['atlas_release_reason'] for row in negatives)),
        terminal_atlas_entry_counts=dict(Counter(row['atlas_entry_reason'] for row in negatives)),
        prefilter_wall_sum_s=sum(times), prefilter_wall_median_s=times[len(times)//2],
        prefilter_wall_p95_s=times[min(len(times)-1, int(.95*len(times)))],
        scored_runs=0, new_native_rpcs=0, gazebo_starts=0, capture_complete=True, replay_possible=True,
        limitation='Partial world BOX necessary-target check; archived native positives are independent prior witnesses. No capacity or success-rate claim.',
        rows=rows)
    passed = (len(negatives) == 107 and all(row['rejected'] and row['release_overlap'] for row in negatives)
              and len(positives) >= 3 and not any(row['rejected'] for row in positives))
    summary['passed'] = passed
    (OUT / 'archive_replay.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({key: value for key, value in summary.items() if key != 'rows'}, indent=2))
    assert passed, 'preserved archive_replay.json contains the failing cases'


if __name__ == '__main__':
    main()
