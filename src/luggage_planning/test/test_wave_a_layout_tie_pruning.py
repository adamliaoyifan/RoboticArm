"""Certified layout preference pruning; no geometric infeasibility claims."""
from dataclasses import replace
import hashlib

import pytest

from luggage_planning.joint_operation.layout_bounds import dominated_or_tied_layout, strictly_dominated_prefix
from luggage_planning.joint_operation.planner import JointSeedHint
from luggage_planning.joint_operation.search_configuration import SearchConfiguration
from luggage_planning.joint_operation.search_session import SearchSession
from test_joint_search import displaced, run
from test_position_batches import batch_bundle, source

SCORE = (False, 10, True, .1, 820, 6, .1, .1)
INCUMBENT = (*SCORE, 100, 'certified')


def alternative(candidate):
    return replace(candidate, candidate_id='other-grasp',
                   pick_entry_seeds=(JointSeedHint('other', (0.,)*6),))


def configured(*, enabled=True, adjacent=False):
    values = batch_bundle()
    values[-1].placement_policy = 'priority'
    values[-1].prune_certified_layout_ties = enabled
    values[-1].adjacent_depth_regions = adjacent
    return values


@pytest.mark.parametrize('invalid', [(), SCORE[:2], SCORE[:7], (*SCORE, 0),
    (*SCORE[:7], float('nan')), (*SCORE[:7], float('inf')), (*SCORE[:7], 'bad')])
def test_partial_or_nonfinite_bounds_never_prune(invalid):
    assert not dominated_or_tied_layout(invalid, INCUMBENT)


def test_exact_layout_and_unchanged_strict_prefix():
    assert dominated_or_tied_layout(SCORE, INCUMBENT)
    assert not dominated_or_tied_layout(SCORE, None)
    assert not dominated_or_tied_layout(SCORE, INCUMBENT[:-1])
    assert not strictly_dominated_prefix(SCORE[:2], INCUMBENT)
    assert strictly_dominated_prefix((False, 11), INCUMBENT)
    assert not dominated_or_tied_layout(SCORE, (*SCORE[:7], float('nan'), 1, 'bad'))


@pytest.mark.parametrize('same_position', [True, False])
@pytest.mark.parametrize('enabled', [True, False])
def test_b1_b5_certified_ties_stop_motion_only_when_enabled(same_position, enabled):
    values = configured(enabled=enabled)
    candidate = values[1]
    other = alternative(candidate) if same_position else displaced(candidate, values[0].snapshot)
    batches = source(((candidate, None), (other, None)), values[2],
                     score=lambda row: SCORE, visit_items=1, resumable=True)
    result = run(values, batches, solution_score=lambda c: SCORE)
    assert result.status == 'PLAN_READY'
    events = [r[1] for r in batches.trace if r[0] == 'position_layout_tie_pruned']
    assert bool(events) == enabled
    assert len(values[5].calls) == (1 if enabled else 2)
    assert all(e['scope'] == 'certified_layout_tie_not_infeasibility' for e in events)
    assert len(result.plan.legs) == 6


@pytest.mark.parametrize('dimension', range(1, 8))
def test_b2_b3_later_strictly_better_layout_is_eligible_and_wins(dimension):
    values = configured()
    candidate = values[1]
    other = displaced(candidate, values[0].snapshot)
    better = list(SCORE)
    better[dimension] = False if dimension == 2 else better[dimension] - .01
    better = tuple(better)
    rows = ((candidate, None), (other, None))
    batches = source(rows, values[2], score=lambda row: SCORE if row[0] is candidate else better,
                     visit_items=1, batch_size=1)
    result = run(values, batches, solution_score=lambda c: SCORE if c.candidate_id == candidate.candidate_id else better)
    assert result.status == 'PLAN_READY' and result.candidate.candidate_id == other.candidate_id
    assert len(values[5].calls) == 2
    assert not dominated_or_tied_layout(better, INCUMBENT)


@pytest.mark.parametrize('failure', ['ik', 'connection', 'certification'])
def test_b4_failed_attempts_never_authorize_pruning(failure):
    values = configured()
    candidate = values[1]
    if failure == 'ik':
        values[3].picks = ()
    elif failure == 'connection':
        values[4].alter = lambda result: replace(result, success=False)
    else:
        values[5].alter = lambda receipt: replace(receipt, valid=False)
    result = run(values, (candidate, alternative(candidate)), solution_score=lambda c: SCORE)
    assert result.plan is None
    assert not any(r[0] == 'position_layout_tie_pruned' for r in result.trace)


def test_b6_adjacent_region_policy_keeps_ties_eligible():
    values = configured(adjacent=True)
    candidate = values[1]
    batches = source(((candidate, None), (alternative(candidate), None)), values[2],
                     score=lambda row: SCORE, adjacent_regions=True, visit_items=1, resumable=True)
    result = run(values, batches, solution_score=lambda c: SCORE, adjacent_depth_regions=True)
    assert result.status == 'PLAN_READY' and len(values[5].calls) == 2
    assert not any(r[0] == 'position_layout_tie_pruned' for r in result.trace)


def test_enqueue_and_stale_pending_ties_are_dropped_but_improvements_survive():
    values = configured()
    candidate, clock = values[1:3]
    batches = source(((candidate, None), (alternative(candidate), None)), clock,
                     score=lambda row: SCORE, visit_items=1)
    batches.prune_certified_layout_ties = True
    position, = batches.next_batch()
    batches.pending[position.key] = position
    batches.incumbent_score = lambda: INCUMBENT
    released = []
    batches.release_position = released.append
    assert batches.next_batch() == ()
    assert released == [position] and position.layout_tie_pruned
    assert len(position.alternatives) == 1 and not batches.pending
    assert {r[1]['stage'] for r in batches.trace if r[0] == 'position_layout_tie_pruned'} == {'pending_cleanup', 'batch_enqueue'}
    # A stale position score must not hide a newly appended better alternative.
    position.alternative_scores.append((*SCORE[:7], 0.))
    batches.pending[position.key] = position
    batches.prune_pending_ties()
    assert position.key in batches.pending


@pytest.mark.parametrize('mode', ['event', 'shadow'])
@pytest.mark.parametrize('unfinished', [False, True])
def test_b7_pruning_releases_consumers_cursors_and_preserves_certificate_roots(monkeypatch, mode, unfinished):
    import luggage_planning.joint_operation.batched_planner as planner_module
    sessions = []
    class ObservedSession(SearchSession):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs, memory_mode=mode)
            sessions.append(self)
        def finish(self):
            assert self.incumbent is not None
            assert set(self.incumbent.dependency_refs) == set(self.pinned)
            assert self.pinned <= self.results.keys()
            assert not any(self.active_consumers.values())
            assert self.enforce_limit()
            super().finish()
    monkeypatch.setattr(planner_module, 'SearchSession', ObservedSession)
    values = configured()
    candidate = values[1]
    other = alternative(candidate)
    if unfinished:
        other = displaced(candidate, values[0].snapshot)
        # Exhaust the first visit after PICK, leaving its cursor suspended.
        # The other position certifies the tie before deferred work resumes.
        values[3].after = lambda phase, kwargs: setattr(values[2], 'now', values[2].now+19.) if phase == 'PICK' else None
    batches = source(((candidate, None), (other, None)), values[2], score=lambda row: SCORE)
    result = run(values, batches, solution_score=lambda c: SCORE)
    assert result.status == 'PLAN_READY'
    assert not any(r[0] == 'memory_shadow_mismatch' for r in result.trace)
    assert all(c.finished and c.iterator is None for p in batches.positions.values() for c in p.cursors)
    if unfinished:
        assert any(r[0] == 'position_work_deferred' for r in result.trace)
        assert any(r[0] == 'position_layout_tie_pruned' and r[1]['stage'] == 'position_dispatch' for r in batches.trace)
    assert sessions[0].shadow_checks > 0 if mode == 'shadow' else True


def test_default_off_identity_is_unchanged_and_on_has_distinct_ownership():
    config = SearchConfiguration()
    legacy = "SearchConfiguration(mode='legacy', allowed_orientation_ids=(<OrientationId.WDH: 'wdh'>, <OrientationId.DWH: 'dwh'>), session_max_bytes=1073741824, pipeline_mode='reference', placement_policy='legacy', identity_reuse=False, candidate_expansion='reference', contact_quality_reuse=False, candidate_group_capacity=4096, contact_quality_cache_capacity=4096)"
    assert config.identity == hashlib.sha256(legacy.encode()).hexdigest()
    assert replace(config, prune_certified_layout_ties=True).identity != config.identity
    with pytest.raises(ValueError, match='BOOLEAN_LAYOUT_TIE_FLAG_REQUIRED'):
        replace(config, prune_certified_layout_ties=1)


def test_full_bound_score_short_circuits_admission_but_keeps_other_targets():
    from luggage_msgs.srv import PrepareJointOperationV2
    from test_search_coverage import coverage_case
    request, _, inputs, owner, local = coverage_case(native_cap=6)
    owner.search_policy.configuration = replace(owner.search_policy.configuration,
        mode='batched', placement_policy='priority', prune_certified_layout_ties=True)
    rejected, admitted, inspected = set(), set(), []
    original = inputs.placement_admission
    class ObservedAdmission:
        def __getattr__(self, name):
            return getattr(original, name)
        def __call__(self, candidate):
            admitted.add(candidate.candidate_id)
            return original(candidate)
    inputs = replace(inputs, placement_admission=ObservedAdmission())
    class CertifiedSource:
        # Incumbent authorization itself is exercised by B1/B4/B7. This
        # boundary control observes actual bound scoring and admission calls.
        prune_certified_layout_ties = True
        adjacent_regions = False
        def __init__(self, rows):
            self.rows = rows
        def __iter__(self):
            return iter(self.rows)
        def incumbent_score(self):
            return INCUMBENT
        def reject_certified_layout(self, score, candidate_id, *, stage):
            assert stage == 'pre_admission' and len(score) == 8
            inspected.append(score)
            if len(rejected) < 9:
                assert dominated_or_tied_layout(score, (*score, 1, 'fixture-certified'))
                rejected.add(candidate_id)
                return True
            return False
    owner.search_policy.candidate_source = lambda rows, **kwargs: CertifiedSource(rows)
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
                             deadline=40., revalidate=lambda *args: True)
    assert response.reason == 'SEARCH_INCOMPLETE', response.reason
    assert len(rejected) == 9 and admitted and not rejected & admitted
    assert len(inspected) > 9
