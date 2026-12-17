"""Mutation tests on the private result and the four-direction schedule."""
from dataclasses import replace
from hashlib import sha256
from types import SimpleNamespace

import pytest

from luggage_msgs.srv import PrepareStudy
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS, OperationBarrier, seal_operation_plan
from luggage_planning.joint_operation.study_node import resolve_request
from luggage_planning.joint_operation.study_search import DirectedStudy, Target, compare
from luggage_planning.joint_operation.study_validation import validate_binding
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.plane_study import Proposal
from luggage_planning.placement_prior.plane_windows import Window
from test_joint_operation_contracts import example_plan


def proposal(angle, center=(0., 0., 0.)):
    return Proposal(Window(1, 2, 30, 20, angle, center), .9, .8, .02, .1, None, 'insufficient_support')


@pytest.fixture
def bound():
    plan = example_plan()
    names = ('align', 'pick_contact', 'pick_lift', 'carry', 'place_release', 'place_retreat')
    legs = []
    for i, (name, original) in enumerate(zip(names, (0, 0, 1, 1, 1, 2), strict=True)):
        leg = plan.legs[original]
        knots = tuple(replace(knot, positions=((i+j)*.05,)*6) for j, knot in enumerate(leg.knots))
        legs.append(replace(leg, name=name, knots=knots))
    snapshot = SimpleNamespace(identity=('map',), world_from_container=Transform((0.,)*3, (0., 0., 0., 1.)))
    identity = replace(plan.identity, snapshot_id=sha256(repr(snapshot.identity).encode()).hexdigest())
    plan = seal_operation_plan(replace(plan, legs=legs, identity=identity, barriers=(
        OperationBarrier(2, 'attachment_confirmed'), OperationBarrier(5, 'release_confirmed'))))
    candidate = SimpleNamespace(scenes=SimpleNamespace(base_identity=snapshot.identity),
        predicted_attachment=plan.predicted_attachment, world_from_pick_tool=plan.world_from_pick_tool)
    model = SimpleNamespace(urdf=SimpleNamespace(joints={
        name: dict(lower=-1., upper=1.) for name in OPERATION_JOINTS}))
    target = Target(0, proposal(0, plan.world_from_settled_box.translation), 180)
    validate_binding(plan, candidate, target, snapshot, model)
    return plan, candidate, target, snapshot, model


@pytest.mark.parametrize('index', range(6))
def test_empty_leg(bound, index):
    plan, *inputs = bound
    broken = list(plan.legs)
    broken[index] = replace(broken[index], knots=())
    with pytest.raises(ValueError, match='STUDY_EMPTY_LEG:' + broken[index].name):
        validate_binding(replace(plan, legs=broken), *inputs)


@pytest.mark.parametrize('field,diagnostic', [
    ('map', 'STUDY_MAP_KEY'), ('attachment', 'STUDY_ATTACHMENT'), ('tool', 'STUDY_TOOL_OFFSET'),
    ('heading', 'STUDY_DIRECTED_POSE'), ('limit', 'STUDY_JOINT_LIMIT'), ('phase', 'STUDY_LOAD_STATE'),
    ('certificate', 'OPERATION_DIGEST_MISMATCH')])
def test_corruption(bound, field, diagnostic):
    plan, candidate, target, snapshot, model = bound
    if field == 'map':
        snapshot.identity = ('changed',)
    elif field == 'attachment':
        candidate.predicted_attachment = None
    elif field == 'tool':
        candidate.world_from_pick_tool = plan.world_from_place_tool
    elif field == 'heading':
        target = replace(target, heading=0)
    elif field == 'limit':
        model.urdf.joints[OPERATION_JOINTS[0]]['upper'] = .01
    elif field == 'phase':
        plan = replace(plan, legs=(replace(plan.legs[0], phase='carry'), *plan.legs[1:]))
    elif field == 'certificate':
        plan = replace(plan, certificate_id='forged')
    with pytest.raises(ValueError, match=diagnostic):
        validate_binding(plan, candidate, target, snapshot, model)


def test_shortlist_and_support_score(bound):
    target = bound[2]
    study = SimpleNamespace(ranked=(target.proposal,), shortlist=(target.proposal,))
    altered = replace(target, proposal=replace(target.proposal, coverage=1.))
    with pytest.raises(ValueError, match='STUDY_RANK_MISMATCH'):
        DirectedStudy(study, altered, None, None)
    with pytest.raises(ValueError, match='STUDY_HEADING_MISMATCH'):
        replace(target, heading=90).placement()


def test_stale_recapture():
    request = PrepareStudy.Request(session_id='one', version=2, request_id='two', confirmed_stamp_ns=1)
    with pytest.raises(ValueError, match='STALE_CAPTURE'):
        resolve_request(request, 30.)


@pytest.mark.parametrize('budget', [1, 5])
def test_finish_round_after_first_success(bound, budget):
    plan = bound[0]
    options = (proposal(90), proposal(0))
    study = SimpleNamespace(ranked=options, shortlist=options, truncated=False)
    seen, summary = [], {}

    def attempt(target):
        seen.append(target.heading)
        if target.heading == 180:
            return None, 'IK_REJECTED'
        return (plan, plan), 'OK'

    result = compare(study, attempt, summary, lambda: len(seen) >= budget)
    assert seen == [0, 90, 180, 270][:budget]
    assert summary['comparison_complete'] == (budget > 1)
    if budget == 1:
        assert result is None
        assert [row['untried'] for row in summary['directions']] == [0, 1, 1, 1]
    else:
        assert result[0].heading == 90
        assert summary['directions'][2]['reason'] == 'IK_REJECTED'


def test_forbidden_commands_and_read_only_observer():
    from watch_study import classify
    assert classify('call_async', '/uld_occ_observer/read_cargo_geometry') == 'other'
    assert classify('call_async', '/uld_occ_observer/commit_cargo_geometry') == 'map_commit'
    assert classify('call_async', '/vacuum/command_v2') == 'vacuum'
    assert classify('issue', '') == 'registration'
    assert classify('send_goal_async', '/joint_operation/execute') == 'execution'
