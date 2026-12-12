"""N2 controls executed with ROS Humble and production placement owners."""
import copy
import gzip
import json
from types import SimpleNamespace

import numpy as np
import pytest

from luggage_packing.horizontal_contact_support import HorizontalContactSupport
from luggage_planning.joint_operation.admission_replay import replay
from packing_policy_reference import compare_rows, evaluate, run_schedule, specification
from research.packing_newton.policy.geometry import cpu
from research.packing_newton.policy.reference.fixtures import grid_for, schedule, translate


def test_decision_digest_excludes_wall_time(tmp_path):
    rows = run_schedule(SimpleNamespace(out=tmp_path), None, specification(), tuning=True)
    with gzip.open(tmp_path / 'tune_decisions.json.gz', 'rb') as stream:
        assert json.loads(stream.read()) == json.loads(json.dumps(rows))
        assert stream.mtime == 0


# Expected labels stay here, outside both decision paths.
@pytest.mark.parametrize('name,reason,ratio', [
    ('flat', None, 1.), ('below', None, 1.), ('above', 'volume_unknown', 1.),
    ('free', 'insufficient_support', 0.), ('unknown', 'unknown_above_floor', 0.),
    ('minus', 'insufficient_support', 17/30), ('equal', None, 18/30),
    ('plus', None, 19/30), ('offcentre', 'insufficient_support', 10/30),
    ('structure', 'insufficient_support', 0.),
])
def test_controls(name, reason, ratio):
    spec = specification()
    key = (name, 0, 0)
    reference, _, states, active, bounds, codes = evaluate((spec, key, None, None))
    actual = cpu(states[None], active[None], bounds[None])[0]
    assert np.array_equal(actual, codes)
    replayed = evaluate((spec, key, actual, None))[0]
    assert [r['policy'] for r in reference] == ['legacy', 'priority']
    for row in reference:
        upper, floor = row['candidates'][:2]
        assert upper['reason'] == reason
        assert upper['support_ratio'] == pytest.approx(ratio, abs=1e-10)
        assert set(row['order']) == set(row['survivors']['release_envelope'])
        assert row['first'] == (row['order'][0] if row['order'] else None)
        assert row['search'] == 'canonical'
        assert row['candidates'][7]['first_rejection_stage'] == 'coarse'
        if name == 'structure':
            assert floor['reason'] == 'volume_occupied'
        if name == 'unknown':
            assert not row['order']
        if name in ('flat', 'below'):
            assert row['candidates'][6]['first_rejection_stage'] == 'release_envelope'
    assert all(v['differences'] == 0 for v in compare_rows(replayed, reference).values())
    if name == 'equal':
        assert reference[0]['order'] == ['c6', 'c4', 'c5', 'c3', 'c0']
        assert reference[1]['order'] == ['c4', 'c6', 'c5', 'c3', 'c0']


def test_offcentre_patch_is_outside_even_before_area_rule():
    # The production ratio gate already rejects. Independently check the
    # actual clipped contact polygon without relaxing the admission threshold.
    contact = (grid_for('offcentre')[9] == 2).T
    first, stop = (17, 18), (23, 23)
    assert not HorizontalContactSupport._centre_in_contact_polygon(
        contact, first, stop, first, stop)


def test_clipped_translation_and_tuning_separation():
    grid = grid_for('flat')
    shifted = translate(grid, -4, 3)
    assert (shifted[:, :3] == 0).all() and (shifted[:, :, -4:] == 0).all()
    assert np.array_equal(shifted[:, 3:, :-4], grid[:, :-3, 4:])
    scoring, tuning = (schedule(specification(), tuning) for tuning in (False, True))
    assert len(set(scoring)) == 640 and len(set(tuning)) == 20
    assert not set(scoring).intersection(tuning)


def test_first_divergence_is_localized_and_original_admission_replays(tmp_path):
    spec, key = specification(), ('flat', 0, 0)
    expected, _, _, _, _, codes = evaluate((spec, key, None, tmp_path))
    codes[0] = 1
    actual = evaluate((spec, key, codes, None))[0]
    assert actual[0]['candidates'][0]['reason'] == 'volume_unknown'
    for diff in compare_rows(actual, expected).values():
        assert diff['differences'] == 1
        assert diff['first_difference']['candidate_id'] == 'c0'
    rows = (tmp_path / 'branches.jsonl').read_text().splitlines()
    for index in (0, 6):
        result = replay(tmp_path, json.loads(rows[index])['replay_sha256'])
        assert result['parity'] and result['accepted'] == (index == 0)


def test_comparison_rejects_same_set_with_changed_order_score_or_position():
    rows = evaluate((specification(), ('flat', 0, 0), None, None))[0]
    for field in ('order', 'score', 'centre_container'):
        actual = copy.deepcopy(rows)
        if field == 'order':
            actual[0]['order'].reverse()
        else:
            actual[0]['candidates'][0][field] = [999.]
        assert compare_rows(actual, rows)['legacy']['differences'] == 1
