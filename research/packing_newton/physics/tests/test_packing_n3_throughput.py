import json

import numpy as np
import pytest

from packing_newton.physics.workload import Release, schedule
from packing_newton.physics.throughput import assess, compare_outputs


def test_seeds_do_not_overlap_or_change_with_batching():
    tune, score = schedule(True), schedule(False)
    assert len(tune) == 128 and len(set(tune)) == 32
    assert len(score) == len(set(score)) == 256
    assert set(tune).isdisjoint(score)
    assert score[0] == Release('F0', 'A', 0)
    assert score[0].offset_mm == (-5, 1)
    assert all(-5 <= value <= 5 for row in tune+score for value in row.offset_mm)


def test_speed_requires_all_runs_and_memory_samples():
    def sample(rate, gib=1):
        return dict(steps_per_s=rate, process_peak_mib=1024, pool_peak_bytes=gib*2**30)
    a, b = [sample(10)]*5, [sample(20)]*5
    assert assess(a, b)['status'] == 'pass'
    assert assess(a, a)['status'] == 'fail'
    assert assess(a, b[1:])['status'] == 'not_evaluated'
    assert assess(a, b[1:]+[sample(40)])['status'] == 'not_evaluated'
    assert assess(a, b[1:]+[sample(20, 29)])['status'] == 'fail'
    assert assess(a, b[1:]+[dict(sample(20), process_peak_mib=None)])['status'] == 'not_evaluated'


def test_first_body_drift_is_fatal(tmp_path):
    row = schedule(False)[0]
    for i, path in enumerate([tmp_path / 'single', tmp_path / 'batch']):
        path.mkdir()
        (path / 'worlds.jsonl').write_text(json.dumps(dict(
            key=row.key, action='floor', offset_mm=row.offset_mm, result={})))
        poses = np.array([[[i*.002, 0, 0, 0, 0, 0, 1]]])
        np.savez(path / '0.npz', poses=poses, speeds=np.zeros((1, 1, 6)),
                 contacts=np.zeros((1, 1, 1), dtype=bool))
    with pytest.raises(ValueError, match='divergence'):
        compare_outputs(tmp_path / 'single', tmp_path / 'batch', False)
