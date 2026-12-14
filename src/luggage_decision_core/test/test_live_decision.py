"""The measured path accepts only the frozen scene and six unchanged legs."""
from dataclasses import asdict, replace
from types import SimpleNamespace

import pytest
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message
from trajectory_msgs.msg import JointTrajectoryPoint
from luggage_msgs.msg import RouteLegV2
from luggage_msgs.srv import ValidateRouteV2
from luggage_decision_tools import live


@pytest.fixture
def draft():
    identity = live.OperationIdentity('request', 'revision', 'snapshot', 'geometry',
                                   'model', 1, 'observation', 2, 3, 'box', 4, 'contact')
    phases = [live.sha256(name) for name in (b'pick', b'carry', b'retreat')]
    route = ValidateRouteV2.Request(request_id='request', scene_revision=phases[0])
    route.scene_digest = live.sha256(''.join(phases).encode())
    route.load_state_scenes = [PlanningScene() for _ in phases]
    for edge, state in zip(live.LEG_NAMES, live.LOAD_STATES):
        leg = RouteLegV2(edge_id=edge, load_state_index=state, carrying=state == 1)
        leg.joint_names = list(live.OPERATION_JOINTS)
        leg.knots.joint_names = list(leg.joint_names)
        for ns in [0, 123456789]:
            point = JointTrajectoryPoint(positions=[0.2] * 6)
            point.time_from_start.nanosec = ns
            leg.knots.points.append(point)
        route.legs.append(leg)
    raw = serialize_message(route)
    result = dict(phase_identities=phases, scene_identity=live.sha256(b'model:observation:scene'),
                  draft_sha256=live.sha256(raw))
    return route, result, identity, raw


def test_exact_knots_and_phase_order(draft):
    route, result, identity, raw = draft
    legs = live.checked_route(raw, result, identity, 'scene')
    assert [leg.phase for leg in legs] == ['pick', 'pick', 'carry', 'carry', 'carry', 'retreat']
    assert all(leg.knots[1].time_from_start_ns == 123456789 for leg in legs)
    assert legs[0].knots[0].positions == (.2,) * 6


@pytest.mark.parametrize('key', ['request_id', 'observation_id', 'model_sha256'])
def test_foreign_request(draft, key):
    route, result, identity, raw = draft
    with pytest.raises(ValueError, match='CPP_ROUTE_'):
        live.checked_route(raw, result, replace(identity, **{key:'other'}), 'scene')


def test_changed_knot(draft):
    route, result, identity, raw = draft
    route.legs[2].knots.points[1].time_from_start.nanosec += 1
    raw = serialize_message(route)
    with pytest.raises(ValueError, match='CPP_ROUTE_DIGEST'):
        live.checked_route(raw, result, identity, 'scene')


def test_swapped_release_scene(draft):
    route, result, identity, raw = draft
    result['phase_identities'][1:] = reversed(result['phase_identities'][1:])
    with pytest.raises(ValueError, match='CPP_ROUTE_SCENE'):
        live.checked_route(raw, result, identity, 'scene')


def test_wrong_load_even_with_new_digest(draft):
    route, result, identity, raw = draft
    route.legs[2].load_state_index = 0
    raw = serialize_message(route)
    result['draft_sha256'] = live.sha256(raw)
    with pytest.raises(ValueError, match='CPP_LEG_IDENTITY'):
        live.checked_route(raw, result, identity, 'scene')


@pytest.mark.parametrize('field', ['world_from_pick_tool', 'box_from_tool', 'world_from_release_tool'])
def test_changed_binding(field):
    box = live.Transform((.1, .2, .3), (0, 0, 0, 1))
    offset = live.Transform((.04, 0, .15), (0, 1, 0, 0))
    target = live.Transform((1., 0, .7), (0, 0, 1, 0))
    bound = SimpleNamespace(world_from_pick_box=box, world_from_pick_tool=box.compose(offset),
                            world_from_settled_box=target)
    selected = dict(world_from_pick_tool=asdict(bound.world_from_pick_tool),
                    box_from_tool=asdict(offset), world_from_release_tool=asdict(target.compose(offset)))
    live.check_binding(bound, selected)
    selected[field] = asdict(box)
    with pytest.raises(ValueError, match='CPP_CONTACT_MISMATCH'):
        live.check_binding(bound, selected)


def test_live_projection_preserves_leg_checks_and_binds_both_images(draft):
    route, result, identity, raw = draft
    expected = live.checked_route(raw, result, identity, 'scene')
    route.load_state_scenes = []
    motion = serialize_message(route)
    result['draft_motion_sha256'] = live.sha256(raw + motion)
    assert live.checked_route(raw, result, identity, 'scene', motion=motion) == expected
    with pytest.raises(ValueError, match='CPP_ROUTE_DIGEST'):
        live.checked_route(raw[:-1], result, identity, 'scene', motion=motion)
    route.legs[2].load_state_index = 0
    changed = serialize_message(route)
    with pytest.raises(ValueError, match='CPP_MOTION_DIGEST'):
        live.checked_route(raw, result, identity, 'scene', motion=changed)
    result['draft_motion_sha256'] = live.sha256(raw + changed)
    with pytest.raises(ValueError, match='CPP_LEG_IDENTITY'):
        live.checked_route(raw, result, identity, 'scene', motion=changed)
