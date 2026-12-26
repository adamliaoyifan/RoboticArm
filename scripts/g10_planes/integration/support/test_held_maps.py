"""S0b negative controls exercise real serialized scenes, including exact cargo."""
from dataclasses import replace

import numpy as np
import pytest
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message

from luggage_description.placement_rotation import PlacementRotation
from luggage_mapping.surface import freeze
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.placement_prior.cargo_scene import collision_object
from luggage_planning.placement_prior.snapshot import build_private_snapshot
from test_study_scene import captured, IDENTITY

from g10_planes.integration.support.held_maps import _native, audit_phase, build_maps
from g10_planes.integration.support.held_scene import HeldCase, Snapshot, Q_HOLD
from g10_planes.integration.support.workload import sizes


def case_and_base(current, cargo=None):
    scene = PlanningScene()
    scene.robot_state.joint_state.name = list(OPERATION_JOINTS)
    scene.robot_state.joint_state.position = list(Q_HOLD)
    if cargo is not None:
        scene.world.collision_objects = [cargo]
    s = current.source
    world = Snapshot(s.scene_revision, s.map_revision, s.geometry_hash, 'model', IDENTITY,
                     current.surface.surface_cdr, serialize_message(scene))
    return HeldCase('carryon', sizes()['carryon'], world, IDENTITY), scene


def test_capacity_is_inclusive_and_never_truncates():
    cells = 1 + np.indices((1, 200, 200)).sum(axis=0) % 2
    current = captured(np.repeat(cells, 5, axis=0))
    result = build_maps(current, case_and_base(current)[0], IDENTITY, owner='unit')
    for phase in ('carry', 'retreat'):
        assert result.report[phase]['boxes'] == 20000
        assert result.report[phase]['lost'] == result.report[phase]['added'] == 0
    assert result.report['path'] == 'native'
    overflow = np.pad(cells, ((0, 0), (0, 1), (0, 0)), constant_values=1)
    overflow[0, -1, 1] = 2
    current = captured(np.repeat(overflow, 5, axis=0))
    with pytest.raises(ValueError, match='HELD_MAP_CAPACITY: height_envelope 20001 > 20000'):
        build_maps(current, case_and_base(current)[0], IDENTITY, owner='unit')


def test_slit_high_point_clipped_ceiling_and_exact_d2_agreement():
    # Unknown and occupied bound a 4 cm slit. The 5 cm gap below the high
    # point must remain open. The last voxel extends only 3 mm to the roof.
    states = np.array([0, 1, 1, 1, 1, 2, 1, 1, 1, 1, 1, 2], np.uint8)
    current = captured(states[:, None, None])
    fields = dict(current.surface.record(), resolution_m=.01, ceiling_z_container=.113)
    current = replace(current, surface=replace(current.surface, record_json=freeze(fields)),
                      volume=replace(current.volume, resolution_m=.01))
    case, scene = case_and_base(current)
    result = build_maps(current, case, IDENTITY, owner='unit')
    d2 = build_private_snapshot(current.surface, scene, 'model', IDENTITY,
                                collision_margin_m=0., volume=current.volume)
    exact = decode_scene(d2.scene_cdr).world.collision_objects
    assert len(exact) == 2 and result.report['path'] == 'native'
    assert [obj.primitives[0].dimensions[2] for obj in exact] == pytest.approx([.06, .003])
    assert result.report['added_cells'] == 0
    for phase in (result.carry, result.retreat):
        assert decode_scene(phase.scene_cdr).world.collision_objects[-2:] == exact
    assert current.volume.states == states.tobytes()


def test_axis_and_source_binding():
    current = captured([[[2]]])
    case, _ = case_and_base(current)
    upright = build_maps(current, case, IDENTITY, owner='unit')
    side = replace(IDENTITY, quaternion_xyzw=PlacementRotation(0., True).quaternion())
    tipped = build_maps(current, case, side, owner='unit')
    assert [r.report['height_m'] for r in (upright, tipped)] == [.25, .40]
    assert upright.report['key'] != tipped.report['key']
    assert upright.report['carry']['key'] != tipped.report['carry']['key']
    assert upright.report['carry']['key'] != upright.report['retreat']['key']
    with pytest.raises(ValueError, match='HELD_MAP_SOURCE_MISMATCH'):
        build_maps(captured([[[2]]], revision=2), case, side, owner='unit')
    changed = replace(current, volume=replace(current.volume, source=replace(current.source, epoch='2')))
    with pytest.raises(ValueError, match='MAP_SURFACE_VOLUME_SOURCE_MISMATCH'):
        build_maps(changed, case, side, owner='unit')


def test_one_missing_cell_and_phase_swap_reject():
    current = captured([[[0, 2, 1]]])
    case, _ = case_and_base(current)
    built = build_maps(current, case, IDENTITY, owner='unit')
    reference = case.scenes(IDENTITY).carry
    args = reference, current.volume, .1, _native(current.volume), built.report
    changed = decode_scene(built.carry.scene_cdr)
    obj = changed.world.collision_objects[-1]
    obj.primitives[0].dimensions[0] = .1
    obj.primitive_poses[0].position.x = .05
    with pytest.raises(ValueError, match='HELD_MAP_COVERAGE: lost=1'):
        audit_phase(serialize_message(changed), *args)
    with pytest.raises(ValueError, match='HELD_PHASE_OR_ENTITY_MISMATCH'):
        audit_phase(built.retreat.scene_cdr, *args)


def test_published_cargo_stays_exact_and_missing_entity_rejects():
    from test_settled_geometry_qualification import fixture
    previous, observed, _, _ = fixture()
    current = captured(np.zeros((10, 10, 10)), volume=observed.volume)
    cargo = collision_object(previous.transformed('world', IDENTITY.translation, IDENTITY.quaternion_xyzw))
    case, _ = case_and_base(current, cargo)
    built = build_maps(current, case, IDENTITY, owner='unit')
    assert built.report['path'] == 'exact_cargo'
    for phase in ('carry', 'retreat'):
        changed = decode_scene(getattr(built, phase).scene_cdr)
        assert changed.world.collision_objects.pop(0) == cargo
        with pytest.raises(ValueError, match='HELD_PHASE_OR_ENTITY_MISMATCH'):
            audit_phase(serialize_message(changed), case.scenes(IDENTITY).for_phase(phase),
                        current.volume, 1., _native(current.volume), built.report)
    with pytest.raises(ValueError, match='CARGO_MAP_SCENE_PUBLICATION_INCOMPLETE'):
        build_maps(current, case_and_base(current)[0], IDENTITY, owner='unit')
