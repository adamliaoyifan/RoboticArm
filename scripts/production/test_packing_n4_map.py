"""Behavioral controls for map parity and production fork decisions."""
import copy

import pytest

from packing_case_export import synthetic_snapshot, write_snapshot
from research.packing_newton.sensors.decisions import ACTIONS, check_forks, compare_maps


def test_same_height_different_unknown_cells_are_detected(tmp_path):
    for name in ('flat', 'below'):
        write_snapshot(tmp_path / name, synthetic_snapshot(name), case_id=name, session='probe',
                       tick=1, scene={'fixture': 'T'})
    assert compare_maps(tmp_path / 'flat', tmp_path / 'flat')['passed']
    result = compare_maps(tmp_path / 'flat', tmp_path / 'below')
    assert not result['passed']
    assert result['max_top_error_m'] == 0.
    assert result['differences']['states'] == 9*16*16
    assert result['differences']['evidence_sources'] == 9*16*16


def test_a_rejection_for_missing_data_does_not_prove_a_blocked_fork():
    worlds = {key: dict(views=[dict(content_sha256='same'), {}, {}]) for key in ACTIONS}
    worlds['F3-open'].update(next=dict(accepted=True, reason=None), target_cells=dict(occupied=0))
    worlds['F3-blocked'].update(next=dict(accepted=False, reason='edge_occupied_overlap'),
                                target_cells=dict(occupied=1))
    check_forks(worlds)
    wrong = copy.deepcopy(worlds)
    wrong['F3-blocked']['next']['reason'] = 'volume_unknown'
    with pytest.raises(ValueError, match='N4_FORK_NOT_OBSERVED'):
        check_forks(wrong)
    wrong = copy.deepcopy(worlds)
    wrong['F3-open']['views'][0]['content_sha256'] = 'unrelated'
    with pytest.raises(ValueError, match='N4_DIFFERENT_HISTORY'):
        check_forks(wrong)
    worlds['F2-bridge']['views'].pop()
    with pytest.raises(ValueError, match='N4_INCOMPLETE_WORLDS'):
        check_forks(worlds)
