"""Phase-local admission controls use an explicit deterministic clock."""
from copy import deepcopy
from dataclasses import replace

import pytest
from luggage_msgs.srv import CheckOperationLocalPhaseV1

from luggage_planning.joint_operation.endpoints import endpoint_evidence
from luggage_planning.joint_operation.phase_endpoints import build_phase_query, phase_evidence
from luggage_planning.joint_operation.planner import JointSeedHint
from test_joint_operation_planner import fixture
from test_joint_operation_endpoints import query as legacy_query, response as legacy_response


def sample(phase='PICK'):
    _, candidate = fixture()
    query = build_phase_query(candidate, phase, request_id='actual-rpc', budget_s=1.)
    response = CheckOperationLocalPhaseV1.Response()
    for name in ('request_id', 'snapshot_id', 'model_sha256', 'phase'):
        setattr(response, name, getattr(query, name))
    response.branches = legacy_response(legacy_query(candidate)).pick_branches[:1]
    response.processed_seed_indices = [0]
    response.complete, response.reason, response.elapsed_s = False, 'DEADLINE', 1.
    return candidate, query, response


def admit(response, query, **kwargs):
    return phase_evidence(response, query, deadline=10., clock=lambda: 2., **kwargs)


def test_verified_branch_survives_incomplete_phase_without_changing_legacy_semantics():
    candidate, query, response = sample()
    result = admit(response, query)
    assert result.valid and not result.complete and result.processed_seed_indices == (0,)
    assert result.branches[0].validation_sources == ('actual-rpc',)
    old_query = legacy_query(candidate)
    old = legacy_response(old_query)
    old.complete, old.reason = False, 'DEADLINE'
    assert not endpoint_evidence(old, old_query, candidate).pick_branches


@pytest.mark.parametrize('kind', ['entry_path', 'exit_path', 'winding', 'identical'])
def test_close_contacts_do_not_merge_native_seed_results(kind):
    _, query, response = sample()
    other = deepcopy(response.branches[0])
    other.seed_index = 1
    if kind == 'entry_path': other.incoming.points[0].positions = [.011]*6
    if kind == 'exit_path': other.outgoing.points[-1].positions = [.029]*6
    if kind == 'winding':
        for path in (other.incoming, other.outgoing):
            for point in path.points: point.positions[-1] += 2*3.141592653589793
    response.branches.append(other)
    response.processed_seed_indices = [0, 1]
    response.reason = 'BRANCH_LIMIT'
    result = admit(response, query)
    assert len(result.branches) == 2
    assert result.branches[0].seed_indices != result.branches[1].seed_indices
    assert (result.branches[0].path_identity == result.branches[1].path_identity) == (kind == 'identical')


@pytest.mark.parametrize('field', ['request_id', 'snapshot_id', 'model_sha256', 'phase'])
def test_foreign_identity_never_publishes_a_witness(field):
    _, query, response = sample()
    setattr(response, field, 'foreign')
    assert not admit(response, query).valid


@pytest.mark.parametrize('kind', ['unprocessed', 'duplicate_seed', 'progress_order', 'false_complete',
    'missing_branch', 'disconnect', 'winding_jump', 'timed', 'nan', 'invalid_query'])
def test_structural_or_progress_corruption_cannot_publish_partial_validity(kind):
    _, query, response = sample()
    if kind == 'unprocessed': response.processed_seed_indices = []
    elif kind == 'duplicate_seed': response.branches *= 2
    elif kind == 'progress_order': response.processed_seed_indices = [1, 0]
    elif kind == 'false_complete': response.complete = True
    elif kind == 'missing_branch': response.reason = 'BRANCH_LIMIT'
    elif kind == 'disconnect': response.branches[0].outgoing.points[0].positions = [.021]*6
    elif kind == 'winding_jump': response.branches[0].incoming.points[0].positions[-1] += 6.28
    elif kind == 'timed': response.branches[0].incoming.points[0].time_from_start.nanosec = 1
    elif kind == 'nan': response.elapsed_s = float('nan')
    else: response.reason = 'INVALID_QUERY: malformed'
    assert not admit(response, query).valid


def test_late_cancelled_and_validation_overrun_cannot_enter_current_session():
    _, query, response = sample()
    assert not phase_evidence(response, query, deadline=2., clock=lambda: 2.).valid
    assert not admit(response, query, cancelled=lambda: True).valid
    clock = iter((1., 3.))
    assert not phase_evidence(response, query, deadline=2., clock=lambda: next(clock)).valid


def test_pick_witness_identity_excludes_other_placement_and_attempt_seed_budget():
    candidate, query, _ = sample()
    moved = replace(candidate, candidate_id='other-placement',
        place_entry=replace(candidate.place_entry, translation=(1., 2., 3.)),
        pick_entry_seeds=(JointSeedHint('new-seed', (0.,)*6),))
    other = build_phase_query(moved, 'PICK', request_id='another-rpc', budget_s=2.,
                               seed_indices=(3, 5), max_branches=1)
    assert other.snapshot_id == query.snapshot_id
    assert tuple(other.seed_indices) == (3, 5)
    assert build_phase_query(moved, 'PLACE', request_id='place', budget_s=1.).snapshot_id != query.snapshot_id
    changed = replace(candidate, scenes=replace(candidate.scenes,
        base_identity=(*candidate.scenes.base_identity, 'new-map')))
    assert build_phase_query(changed, 'PICK', request_id='map', budget_s=1.).snapshot_id != query.snapshot_id


@pytest.mark.parametrize('indices,limit', [((), 1), ((0, 0), 1), ((8,), 1), ((0,), 3)])
def test_seed_scope_is_explicit_and_bounded(indices, limit):
    candidate, _, _ = sample()
    with pytest.raises(ValueError, match='INVALID_SEED_OR_BRANCH_BUDGET'):
        build_phase_query(candidate, 'PICK', request_id='bad', budget_s=1.,
                          seed_indices=indices, max_branches=limit)
