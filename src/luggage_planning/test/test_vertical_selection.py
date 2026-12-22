"""An issued gap belongs to one frozen policy and one directed pair of box poses."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from luggage_planning.joint_operation.place_targets import placement_waypoints
from luggage_planning.joint_operation.vertical_policy import (
    VerticalPolicy, VerticalProfile, load_policy)
from luggage_planning.joint_operation.vertical_selection import VerticalSelection
from luggage_planning.placement_prior.contracts import Transform
from test_joint_operation_issuance import registry, plan


@pytest.fixture
def policy():
    return replace(load_policy(Path(__file__).parents[1]/'config/vertical_adaptive.yaml'), vertical=VerticalPolicy(
        mode='adaptive', guide_family='adaptive', release_gap_candidates_m=(.05, .01),
        max_combined_release_drop_m=.06, profiles=(VerticalProfile('low', .005, .02, .035),)))


@pytest.fixture
def choice(policy):
    return VerticalSelection(policy.digest, .01, .005, .02, .035, 'p0')


def test_release_gap_applied_once_in_container_axes(choice, policy):
    choice.validate(policy)
    origin = Transform((0, 0, 0), (0, 0, 0, 1))
    q = 2**-.5
    container = Transform((1, 2, 3), (0, q, 0, q))
    settled, release, tool, entry, retreat = placement_waypoints(
        container, origin, origin, measured_height=.2, vertical=choice)
    assert release.translation == pytest.approx((1.01, 2, 3))
    assert entry.translation == pytest.approx((1.03, 2, 3))
    assert retreat.translation == pytest.approx((1.045, 2, 3))
    assert tool == release
    choice.check_release(container, settled, release)
    for xyz in ((1, 2, 3.01), (1.02, 2, 3), (1.01, 2.001, 3)):
        with pytest.raises(ValueError, match='RELEASE_SETTLED_POLICY_MISMATCH'):
            choice.check_release(container, settled, replace(release, translation=xyz))


@pytest.mark.parametrize('changes', [
    dict(release_gap_m=.025), dict(release_gap_m=float('nan')), dict(policy_digest='0'*64),
    dict(entry_above_release_m=.005), dict(retreat_above_release_m=.02),
    dict(guide_id='p1'), dict(crossing_above_settled_m=.006)])
def test_refuse_altered_selection(policy, choice, changes):
    with pytest.raises(ValueError):
        replace(choice, **changes).validate(policy)


def test_issued_selection_cannot_be_dropped_or_rebound(choice):
    p = plan()
    now = [1.]
    owner = registry(clock=lambda: now[0], lifetime_s=2.)
    owner.issue(p, vertical=choice)
    assert owner.vertical_selection(p) == choice
    for value in (None, replace(choice, release_gap_m=.05)):
        with pytest.raises(ValueError, match='VERTICAL_REBIND_REFUSED'):
            owner.issue(p, vertical=value)
    now[0] = 3.
    with pytest.raises(ValueError, match='NOT_CURRENTLY_ISSUED'):
        owner.vertical_selection(p)


def test_owner_refuses_v2_and_policy_mismatch(choice):
    from luggage_msgs.srv import CheckPreparedOperationV2, CheckPreparedOperationV3
    from luggage_planning.joint_operation.adapters import operation_plan_to_message
    from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
    p = plan()
    node = SimpleNamespace(issued=registry())
    node.issued.issue(p, vertical=choice)
    wire = operation_plan_to_message(p, p.identity, p.plan_digest)
    for api, kwargs, expected in (
        (CheckPreparedOperationV2, {}, False),
        (CheckPreparedOperationV3, dict(policy_digest='bad'), False),
        (CheckPreparedOperationV3, dict(policy_digest=choice.policy_digest), True)):
        result = JointOperationPrepareNode._check_prepared(
            node, api.Request(plan=wire, **kwargs), api.Response())
        assert result.current is expected, result.reason
        if expected:
            assert VerticalSelection.from_response(result) == choice


def test_owner_query_requires_same_policy_and_choice(policy, choice):
    from luggage_msgs.srv import CheckPreparedOperationV3
    from luggage_msgs.msg import JointOperationPlanV2
    from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
    from dataclasses import asdict
    ports = object.__new__(OperationRuntimePorts)
    ports.vertical_policy, ports.vertical = policy, None
    ports.message, ports.check_type = JointOperationPlanV2(), CheckPreparedOperationV3
    ports.check_client = object()
    def lookup(client, request, deadline, stage):
        assert request.policy_digest == policy.digest
        return CheckPreparedOperationV3.Response(current=True, **asdict(choice))
    ports.rpc = SimpleNamespace(call=lookup)
    with pytest.raises(ValueError, match='SELECTION_REQUIRED'):
        _ = ports.release_gap_m
    result = ports._check_owner(1.)
    ports.vertical = VerticalSelection.from_response(result)
    assert ports.release_gap_m == .01
    ports.vertical = replace(choice, release_gap_m=.05)
    with pytest.raises(ValueError, match='REBIND_REFUSED'):
        ports._check_owner(2.)
