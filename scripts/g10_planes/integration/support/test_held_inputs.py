"""Tamper controls at the offline attachment and initial scene boundary."""
from dataclasses import replace
from types import SimpleNamespace

import pytest
from rclpy.serialization import serialize_message

from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.scenes import validate_phase_payloads
from g10_planes.integration.support.held_scene import (
    Q_HOLD, WORLD, HeldCase, controlled_world, known_geometry, s20_model, tcp)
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
