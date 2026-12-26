"""Tamper controls at the offline attachment and initial scene boundary."""
from dataclasses import replace
from types import SimpleNamespace

import pytest
from rclpy.serialization import serialize_message

from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.scenes import validate_phase_payloads
from g10_planes.integration.support.held_scene import (
    Q_HOLD, WORLD, HeldCase, controlled_world, known_geometry, s20_model, tcp, with_feedback)
from g10_planes.integration.support.selection import empty_map
from g10_planes.integration.support.workload import INNER, sizes


@pytest.fixture(scope='module')
def case():
    xml, srdf = s20_model()
    model = EndpointModel(xml, srdf, position_tolerance_m=.002, orientation_tolerance_rad=.02)
    stack = SimpleNamespace(robot_description_semantic=srdf, model=model)
    return HeldCase('large', sizes()['large'], controlled_world(stack, empty_map(INNER)), tcp(model, Q_HOLD))


def test_largest_payload_starts_wholly_outside(case):
    held = WORLD.inverse().compose(case.start_tcp).compose(case.tcp_from_box)
    assert held.translation[0] - case.wdh[0]/2 > INNER[0]/2
    assert abs(held.quaternion_xyzw[3]) > .999999


@pytest.mark.parametrize('damage', ('joint', 'duplicate', 'attached'))
def test_initial_scene_cannot_rebind_another_load_or_state(case, damage):
    scene = decode_scene(case.world.scene_cdr)
    if damage == 'joint':
        scene.robot_state.joint_state.position[0] += .1
    if damage == 'duplicate':
        scene.world.collision_objects[0].id = case.name
    if damage == 'attached':
        scene = decode_scene(case.scenes(WORLD).carry.scene_cdr)
    changed = replace(case.world, scene_cdr=serialize_message(scene))
    with pytest.raises(ValueError):
        replace(case, world=changed).scenes(WORLD)


@pytest.mark.parametrize('damage', ('geometry','attachment','duplicate'))
def test_phase_payload_verifier_rejects_tampering(case, damage):
    phases = case.scenes(WORLD)
    decoded = [decode_scene(s.scene_cdr) for s in (phases.pick, phases.carry, phases.retreat)]
    load = decoded[1].robot_state.attached_collision_objects
    if damage == 'geometry':
        load[0].object.primitives[0].dimensions[0] += .1
    if damage == 'attachment':
        load[0].object.primitive_poses[0].position.z += .1
    if damage == 'duplicate':
        load.append(load[0])
    with pytest.raises(ValueError):
        validate_phase_payloads(decoded, pickup_object_id=case.name, geometry=known_geometry(case.wdh),
            world_from_pick_box=case.start_tcp.compose(case.tcp_from_box), world_from_settled_box=WORLD)


def test_runtime_scene_replaces_only_the_reported_joints(case):
    carry = case.scenes(WORLD).carry
    changed = tuple(v + .001 for v in Q_HOLD)
    actual = with_feedback(carry, changed)
    assert actual.identity != carry.identity
    assert tuple(decode_scene(actual.scene_cdr).robot_state.joint_state.position) == changed
    assert decode_scene(with_feedback(actual, Q_HOLD).scene_cdr) == decode_scene(carry.scene_cdr)
    with pytest.raises(ValueError, match='STALE_FEEDBACK_SCENE'):
        with_feedback(replace(carry, scene_cdr=actual.scene_cdr), changed)
    with pytest.raises(ValueError, match='FEEDBACK_JOINT_ORDER_MISMATCH'):
        with_feedback(carry, changed[:-1])


def test_approach_hint_uses_tool_geometry(case):
    from g10_planes.integration.support.held_route import Q_APPROACH, approach_hint
    xml, srdf = s20_model()
    model = EndpointModel(xml, srdf, position_tolerance_m=.002, orientation_tolerance_rad=.02)
    assert tcp(model, Q_APPROACH).translation == pytest.approx((-.61, .10, 1.31), abs=.00001)
    assert approach_hint(model, case.wdh, Q_HOLD) is None
    assert approach_hint(model, case.wdh, (1.68, -.89, 1.22, -1.90, -1.56, -1.46)) == Q_APPROACH


@pytest.mark.parametrize('fault', ('none', 'refused', 'moved', 'attached'))
def test_finalization_transfers_one_object_and_stays_idempotent(case, tmp_path, fault):
    from time import monotonic
    from g10_planes.integration.support.held_archive import HeldArchive
    snapshot = case.scenes(WORLD).retreat
    port = HeldArchive(snapshot, case.name, 'digest', monotonic()+3, tmp_path, refuse=fault == 'refused')
    if fault == 'moved':
        obj = next(o for o in port.live.world.collision_objects if o.id == case.name)
        obj.primitive_poses[0].position.x += .1
    if fault == 'attached':
        port.live = decode_scene(case.scenes(WORLD).carry.scene_cdr)
    if fault != 'none':
        with pytest.raises(ValueError, match={'refused': 'FINALIZE_OWNED_WORLD_REFUSED',
                'moved': 'OWNED_WORLD_OBJECT_CHANGED', 'attached': 'CANNOT_FINALIZE_ATTACHED_PAYLOAD'}[fault]):
            port.finalize_world()
        assert not port.finalized and not (tmp_path/'archived.cdr').exists()
        return
    port.finalize_world()
    port.finalize_world()
    ids = [o.id for o in decode_scene((tmp_path/'archived.cdr').read_bytes()).world.collision_objects]
    assert port.finalized and ids.count('joint-operation-placed:digest') == 1 and case.name not in ids
