"""Assembly behavior with explicit port doubles; no physical FK certificate."""
from dataclasses import replace
import hashlib
import math

import pytest

from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.contracts import admit_operation_plan, operation_digest
from luggage_planning.joint_operation.planner import (
    JointOperationPlanner, LocalEndpointEvidence, LocalJointBranch,
    OperationCandidate, OperationCertification,
)
from test_joint_operation_contracts import example_plan
from test_joint_operation_scenes import baseline, compose


def joints(value, j6=None):
    return (value,)*5+(value if j6 is None else j6,)


def branch(name, value, *, j6=None):
    return LocalJointBranch(name, (joints(value, j6), joints(value+.005, j6)),
        (joints(value+.005, j6), joints(value+.01, j6)))


def fixture():
    plan = example_plan()
    scenes = compose(baseline())
    identity = replace(plan.identity,
        snapshot_id=hashlib.sha256(repr(scenes.base_identity).encode()).hexdigest())
    candidate = OperationCandidate('candidate', plan.world_from_pick_box,
        plan.world_from_pick_tool, plan.world_from_place_box, plan.world_from_place_tool,
        plan.world_from_settled_box, plan.predicted_attachment, scenes,
        plan.world_from_pick_tool, plan.world_from_pick_tool,
        plan.world_from_place_tool, plan.world_from_place_tool)
    return identity, candidate


class Clock:
    now = 10.
    def __call__(self):
        return self.now


class Endpoints:
    def __init__(self, identity, candidate):
        self.calls = []
        self.evidence = LocalEndpointEvidence(candidate.candidate_id, identity.model_sha256,
            candidate.scenes.digests, candidate.predicted_attachment.digest(), True, 'fixture',
            (branch('p0', .01), branch('p1', .04, j6=6.4)), (branch('s0', .08, j6=6.5),))
    def solve(self, candidate, **kwargs):
        self.calls.append((candidate, kwargs))
        return self.evidence


class Connections:
    def __init__(self, fail_first_carry=False):
        self.calls = []
        self.fail_first_carry = fail_first_carry
        self.alter = lambda result: result
    def connect(self, snapshot, start, goal, **kwargs):
        self.calls.append((snapshot, start, goal, kwargs))
        if self.fail_first_carry and kwargs['request_id'].endswith(':p0:s0:carry'):
            return GeometricConnection(False, False, 'search exhausted')
        n = max(1, math.ceil(max(abs(a-b) for a,b in zip(start,goal))/.009))
        rows = (start,)+tuple(tuple(a+(b-a)*i/n for a,b in zip(start,goal))
                             for i in range(1,n))+(goal,)
        return self.alter(GeometricConnection(True, True, 'fixture', rows, len(rows)))


class Certification:
    def __init__(self):
        self.calls = []
        self.alter = lambda receipt: receipt
    def certify(self, draft, candidate, **kwargs):
        self.calls.append((draft, candidate, kwargs))
        return self.alter(OperationCertification(draft.identity, draft.candidate_id,
            operation_digest(draft), candidate.scenes.digests, True, 'fixture only', 'fixture-cert'))


def ports(**kwargs):
    identity, candidate = fixture()
    ep, connection, cert, clock = Endpoints(identity, candidate), Connections(), Certification(), Clock()
    planner = JointOperationPlanner(ep, connection, cert, velocity_scale=.2,
        acceleration_scale=.1, certification_reserve_s=.2, clock=clock, **kwargs)
    return identity, candidate, ep, connection, cert, clock, planner


def prepare(bundle, **kwargs):
    identity, candidate, _, _, _, _, planner = bundle
    return planner.prepare(identity, joints(0.), (candidate,), budget_s=5., **kwargs)


def test_failed_carry_tries_another_pick_branch_and_preserves_full_joint6_winding():
    bundle = ports()
    identity, candidate, ep, connection, cert, _, _ = bundle
    connection.fail_first_carry = True
    result = prepare(bundle)
    assert result.status == 'PLAN_READY'
    plan = result.plan
    admit_operation_plan(plan, identity, plan.plan_digest)
    assert len(ep.calls) == 1 and len(connection.calls) == 4 and len(cert.calls) == 1
    assert [c[0] for c in connection.calls] == [candidate.scenes.pick, candidate.scenes.carry]*2
    assert plan.legs[1].knots[-1].positions[-1] == 6.4
    assert plan.legs[4].knots[-1].positions[-1] == 6.5
    assert tuple(leg.phase for leg in plan.legs) == ('pick', 'pick', 'carry', 'carry', 'carry', 'retreat')
    assert tuple(b.before_leg_index for b in plan.barriers) == (2, 5)
    assert all(a.time_from_start_ns < b.time_from_start_ns for leg in plan.legs
               for a,b in zip(leg.knots, leg.knots[1:]))
    assert plan.world_from_settled_box == candidate.world_from_settled_box
    assert plan.certificate_id == 'fixture-cert'
    assert cert.calls[0][0].certificate_id == 'pending-native-certification'
    assert cert.calls[0][2]['deadline'] > connection.calls[0][3]['deadline']


def test_carry_child_expiry_preserves_time_for_next_known_branch():
    bundle = ports(max_branch_attempts=2)
    _, _, endpoints, connection, certifier, clock, _ = bundle
    endpoints.evidence = replace(endpoints.evidence,
        pick_branches=endpoints.evidence.pick_branches[:1],
        place_branches=(branch('s0', .08), branch('s1', .12)))
    original = connection.connect

    def expire_first(snapshot, start, goal, **kwargs):
        response = original(snapshot, start, goal, **kwargs)
        if kwargs['request_id'].endswith(':s0:carry'):
            clock.now = kwargs['deadline'] + .001
        return response  # Even a success arriving late must be discarded.

    connection.connect = expire_first
    result = prepare(bundle)
    assert result.status == 'PLAN_READY', result.trace
    calls = [call for call in connection.calls if call[3]['request_id'].endswith(':carry')]
    assert len(calls) == 2
    assert calls[0][3]['deadline'] == pytest.approx(12.4)
    assert calls[1][3]['deadline'] == pytest.approx(14.8)
    assert len(certifier.calls) == 1
    assert certifier.calls[0][2]['deadline'] == 15.
    assert result.plan.legs[4].knots[0].positions == branch('s1', .12).incoming[0]
    assert clock.now < 14.8


def test_single_known_branch_keeps_full_remaining_planning_time():
    bundle = ports()
    bundle[2].evidence = replace(bundle[2].evidence,
        pick_branches=bundle[2].evidence.pick_branches[:1])
    result = prepare(bundle)
    assert result.status == 'PLAN_READY'
    carry = [call for call in bundle[3].calls if call[3]['request_id'].endswith(':carry')]
    assert len(carry) == 1 and carry[0][3]['deadline'] == pytest.approx(14.8)


@pytest.mark.parametrize('certificate_result', ['valid', 'refused', 'late'])
def test_scored_candidate_keeps_certification_reserve_after_search_slice(
        monkeypatch, certificate_result):
    """A timely geometric route still needs timing and independent certification."""
    import luggage_planning.joint_operation.planner as core
    bundle = ports(max_branch_attempts=1)
    _, _, endpoints, connection, certifier, clock, _ = bundle
    endpoints.evidence = replace(endpoints.evidence,
        pick_branches=endpoints.evidence.pick_branches[:1])
    connect = connection.connect
    timed_leg = core.timed_operation_leg

    def timely_route(snapshot, start, goal, **kwargs):
        result = connect(snapshot, start, goal, **kwargs)
        if kwargs['request_id'].endswith(':carry'):
            clock.now = kwargs['deadline'] - .01
        return result

    def parameterize(*args, **kwargs):
        result = timed_leg(*args, **kwargs)
        if args[0] == 'align':
            clock.now += .04  # Accepted geometry, then timing crosses the slice.
        return result

    def certification(receipt):
        limit = certifier.calls[-1][2]['deadline']
        assert limit == pytest.approx(11.2)  # Existing .2s reserve, not the 15s total.
        clock.now = limit + .001 if certificate_result == 'late' else clock.now + .03
        return replace(receipt, passed=certificate_result != 'refused')

    connection.connect = timely_route
    certifier.alter = certification
    monkeypatch.setattr(core, 'timed_operation_leg', parameterize)
    result = prepare(bundle, candidate_deadline=lambda _: 11., solution_score=lambda _: ())
    assert len(certifier.calls) == 1
    assert (result.status == 'PLAN_READY') == (certificate_result == 'valid')
    assert (result.plan is not None) == (certificate_result == 'valid')
    assert clock.now < 15.


def test_scored_candidate_certification_reserve_never_extends_request_deadline():
    bundle = ports()
    result = prepare(bundle, candidate_deadline=lambda _: 20., solution_score=lambda _: ())
    assert result.status == 'PLAN_READY'
    assert bundle[4].calls[0][2]['deadline'] == pytest.approx(15.)


def test_scored_candidate_late_geometry_cannot_use_certification_reserve():
    bundle = ports(max_branch_attempts=1)
    _, _, endpoints, connection, certifier, clock, _ = bundle
    endpoints.evidence = replace(endpoints.evidence,
        pick_branches=endpoints.evidence.pick_branches[:1])
    connect = connection.connect

    def late_route(snapshot, start, goal, **kwargs):
        result = connect(snapshot, start, goal, **kwargs)
        if kwargs['request_id'].endswith(':carry'):
            clock.now = kwargs['deadline'] + .001
        return result

    connection.connect = late_route
    result = prepare(bundle, candidate_deadline=lambda _: 11., solution_score=lambda _: ())
    assert result.plan is None and not certifier.calls


@pytest.mark.parametrize('field,value', [('complete',False), ('model_sha256','stale'),
    ('candidate_id','other'), ('phase_scene_digests',('stale',)*3), ('attachment_digest','stale'),
    ('pick_branches',()), ('place_branches',())])
def test_unbound_or_incomplete_local_evidence_never_connects(field,value):
    bundle = ports()
    ep, connection, cert = bundle[2:5]
    ep.evidence = replace(ep.evidence, **{field:value})
    result = prepare(bundle)
    assert result.status == 'SEARCH_INCOMPLETE' and result.plan is None
    assert not connection.calls and not cert.calls


@pytest.mark.parametrize('field,value', [('passed',False), ('certificate_id',''),
    ('candidate_id','other'), ('draft_digest','stale'), ('phase_scene_digests',('stale',)*3)])
def test_bad_certification_returns_no_partial_plan(field,value):
    bundle = ports()
    cert = bundle[4]
    cert.alter = lambda receipt: replace(receipt, **{field:value})
    result = prepare(bundle)
    assert result.status == 'SEARCH_INCOMPLETE' and result.plan is None
    assert cert.calls and any(row[1] == 'WHOLE_CHAIN_CERTIFICATION_REFUSED' for row in result.trace)


def test_missing_certificate_or_wrong_independent_identity_refuses():
    for alter in (lambda receipt: None,
                  lambda receipt: replace(receipt, identity=replace(receipt.identity, map_revision=8))):
        bundle = ports()
        bundle[4].alter = alter
        assert prepare(bundle).plan is None


@pytest.mark.parametrize('field,value', [('snapshot_id','stale'), ('model_sha256','other'),
                                       ('geometry_hash','other'), ('map_revision',8)])
def test_candidate_must_match_pinned_request_before_local_search(field,value):
    identity, candidate, ep, connection, cert, _, planner = ports()
    result = planner.prepare(replace(identity, **{field:value}), joints(0.), (candidate,), budget_s=5.)
    assert result.plan is None and not ep.calls and not connection.calls and not cert.calls


def test_deadline_after_native_call_discards_success_and_respects_cancel():
    bundle = ports()
    _, _, _, connection, cert, clock, _ = bundle
    def late(result):
        clock.now += 5.
        return result
    connection.alter = late
    assert prepare(bundle).plan is None
    assert not cert.calls
    cancelled = ports()
    assert prepare(cancelled, cancelled=lambda: True).status == 'CANCELLED'
    assert not cancelled[2].calls


def test_deadline_after_certificate_never_returns_ready():
    bundle = ports()
    def late(receipt):
        bundle[5].now += 5.
        return receipt
    bundle[4].alter = late
    result = prepare(bundle)
    assert result.plan is None and result.status == 'SEARCH_INCOMPLETE'


def test_branch_budget_bounds_failed_connections_and_alignment_is_cached():
    bundle = ports(max_branch_attempts=2)
    ep, connection = bundle[2:4]
    ep.evidence = replace(ep.evidence, place_branches=(branch('s0',.08), branch('s1',.12)))
    connection.fail_first_carry = True
    original = connection.connect
    def fail_carry(snapshot,start,goal,**kwargs):
        response = original(snapshot,start,goal,**kwargs)
        return GeometricConnection(False,False,'fixture miss') if kwargs['request_id'].endswith(':carry') else response
    connection.connect = fail_carry
    result = prepare(bundle)
    assert result.plan is None
    assert len(connection.calls) == 3  # one cached alignment, two carrying attempts
    assert any(row[1] == 'BRANCH_CAP_OR_DEADLINE' for row in result.trace)


def test_release_world_obstacle_failure_from_certifier_refuses_entire_plan():
    bundle = ports()
    def blocked(receipt):
        assert bundle[4].calls[-1][1].scenes.retreat != bundle[4].calls[-1][1].scenes.carry
        return replace(receipt, passed=False, reason='released box blocks retreat')
    bundle[4].alter = blocked
    assert prepare(bundle).plan is None


def test_connection_endpoint_change_and_undersampling_do_not_reach_certifier():
    for alter in (lambda r: replace(r,positions=(joints(1.),)+r.positions[1:]),
                  lambda r: replace(r,positions=(r.positions[0],joints(2.),r.positions[-1]))):
        bundle=ports()
        bundle[3].alter=alter
        assert prepare(bundle).plan is None and not bundle[4].calls


def test_failed_pick_alignment_skips_its_place_alternatives():
    bundle=ports(max_branch_attempts=2)
    ep,connection=bundle[2:4]
    ep.evidence=replace(ep.evidence,place_branches=(branch('s0',.08),branch('s1',.12)))
    original=connection.connect
    def miss(snapshot,start,goal,**kwargs):
        response=original(snapshot,start,goal,**kwargs)
        return GeometricConnection(False,False,'align miss') if ':p0:' in kwargs['request_id'] else response
    connection.connect=miss
    assert prepare(bundle).status=='PLAN_READY'
    assert len(connection.calls)==3
    assert all(':p0:s1:' not in c[3]['request_id'] for c in connection.calls)


def test_absolute_deadline_includes_prior_input_work_without_resetting_budget():
    bundle = ports()
    identity,candidate,ep,connection,cert,clock,planner = bundle
    result = planner.prepare(identity,joints(0.),(candidate,),budget_s=5.,absolute_deadline=12.)
    assert result.status == 'PLAN_READY'
    assert ep.calls[0][1]['deadline'] == pytest.approx(11.8)
    assert cert.calls[0][2]['deadline'] == 12.
    assert planner.prepare(identity,joints(0.),(candidate,),budget_s=5.,absolute_deadline=9.).plan is None


def test_candidate_branch_cap_preserves_a_global_attempt_for_valid_fallback():
    bundle = ports(max_branch_attempts=3,max_branch_attempts_per_candidate=2)
    identity,candidate,ep,connection,cert,_,planner = bundle
    ep.evidence = replace(ep.evidence,place_branches=(branch('s0',.08),branch('s1',.12)))
    original_solve = ep.solve
    def solve(current,**kwargs):
        return replace(original_solve(current,**kwargs),candidate_id=current.candidate_id)
    ep.solve = solve
    original_connect = connection.connect
    def connect(snapshot,start,goal,**kwargs):
        result = original_connect(snapshot,start,goal,**kwargs)
        if kwargs['request_id'].startswith(identity.request_id+':candidate:') and kwargs['request_id'].endswith(':carry'):
            return GeometricConnection(False,False,'deep fixture connection miss')
        return result
    connection.connect = connect
    fallback = replace(candidate,candidate_id='fallback')
    result = planner.prepare(identity,joints(0.),(candidate,fallback),budget_s=5.)
    assert result.status == 'PLAN_READY' and result.plan.candidate_id == 'fallback'
    assert [row[0].candidate_id for row in ep.calls] == ['candidate','fallback']
    assert sum(call[3]['request_id'].endswith(':carry') for call in connection.calls) == 3
    assert ('candidate','CANDIDATE_BRANCH_CAP') in result.trace


@pytest.mark.parametrize("successful_index", [8, 15])
def test_default_contact_budget_reaches_later_placement_slots(successful_index):
    bundle = ports()
    identity, candidate, endpoints, _, _, _, planner = bundle
    calls = []
    def solve(bound, **kwargs):
        calls.append(bound.candidate_id)
        evidence = replace(endpoints.evidence, candidate_id=bound.candidate_id)
        if len(calls) <= successful_index:
            return replace(evidence, reason='NO_PLACE_LOCAL_BRANCH', place_branches=())
        return evidence
    endpoints.solve = solve
    candidates = tuple(replace(candidate, candidate_id=f'slot-{i//2}:contact-{i%2}')
                       for i in range(16))
    result = planner.prepare(identity, joints(0.), candidates, budget_s=5.)
    assert result.status == 'PLAN_READY'
    assert result.plan.candidate_id == candidates[successful_index].candidate_id
    assert calls == [c.candidate_id for c in candidates[:successful_index+1]]
    assert not any(row[:2] == ('budget', 'CANDIDATE_CAP') for row in result.trace)
