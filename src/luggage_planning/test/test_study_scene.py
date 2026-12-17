"""Pinned request behavior through real private builders and ROS scene bytes."""
from dataclasses import asdict, replace
import hashlib
import math

from moveit_msgs.msg import PlanningScene
import numpy as np
import pytest
from rclpy.serialization import deserialize_message, serialize_message

from luggage_mapping.snapshot import MapSnapshot, MapVolume
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface, freeze
from luggage_planning.joint_operation.scenes import validate_phase_payloads
from luggage_planning.joint_operation.study_scene import StudySceneProvider
from luggage_planning.joint_operation.study_scene_map import audit_scene
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import COLUMN_PREFIX
from test_joint_operation_contracts import example_plan
from test_joint_operation_scenes import baseline

IDENTITY = Transform((0., 0., 0.), (0., 0., 0., 1.))
OWNER = 'owner-1'


def captured(cells, *, active=None, revision=1, volume=None, ceiling=None):
    states = np.array(cells, np.uint8)
    nz, ny, nx = states.shape
    if volume is None:
        source = OperationMapSource('scene', 'hull', 1, revision, 2, 100, 'a'*64, 'ros', 1,
                                    hashlib.sha256(states).hexdigest())
        volume = MapVolume(source, .1, (0., 0., 0.), (nx, ny, nz), states.tobytes(),
                           (True,)*states.size if active is None else tuple(active))
    source = volume.source
    surface = dict(scene_revision=source.scene_revision, geometry_hash=source.geometry_hash,
                   frame_id='container_link', map_revision=source.map_revision,
                   content_digest=source.content_sha256, origin_xy_container=[0., 0.],
                   resolution_m=.1, floor_z_container=0., ceiling_z_container=ceiling or nz/10,
                   state=[['unknown']*ny]*nx, surface_z_container=[[None]*ny]*nx)
    confirmed = ConfirmedSurface(freeze(surface), b'surface', freeze(
        dict(source='observer', observer_source=asdict(source))))
    return MapSnapshot(source, confirmed, volume)


def provider(current, height=.1):
    return StudySceneProvider(current, owner_id=OWNER, envelope_height_m=height, owned_pickup_id='pickup_box')


def decode(snapshot):
    return deserialize_message(snapshot.scene_cdr, PlanningScene)


def phase_arguments():
    plan = example_plan()
    return dict(pickup_object_id='pickup_box', geometry=plan.predicted_attachment,
                world_from_pick_box=plan.world_from_pick_box,
                world_from_settled_box=plan.world_from_settled_box)


@pytest.mark.parametrize('expected', [20000, 20001])
def test_checkerboard_inclusive_limit_and_full_failure_count(expected):
    cells = 1 + np.indices((1, 200, 200)).sum(axis=0) % 2
    if expected > 20000:
        cells = np.pad(cells, ((0, 0), (0, 1), (0, 0)), constant_values=1)
        cells[0, -1, 1] = 2
    current = captured(cells)
    session = provider(current)
    args = (current, PlanningScene(), 'model', IDENTITY)
    if expected == 20000:
        scene = session.build(*args, owner_id=OWNER)
        assert np.array_equal(_raster(scene, current.volume, .1, (0.,)*3, expected), cells == 2)
        assert session.events[-1]['lost_cells'] == 0
    else:
        with pytest.raises(ValueError, match='height_envelope 20001 > 20000'):
            session.build(*args, owner_id=OWNER)
        with pytest.raises(ValueError, match='STUDY_BASELINE_REQUIRED'):
            session.phases(current, owner_id=OWNER, **phase_arguments())
    assert session.events[-1]['boxes'] == session.events[-1]['native_boxes'] == expected


@pytest.mark.parametrize('states,active,blocked', [
    ([2, 1, 1, 1], [True]*4, [1, 0, 0, 0]),
    ([1, 1, 2, 1], [True]*4, [1, 1, 1, 0]),
    ([0, 1, 1, 0], [True]*4, [1, 0, 0, 1]),
    ([0, 1, 1, 0], [True, False, True, True], [1, 0, 0, 1]),
    ([2, 0, 2, 0], [True, True, False, True], [1, 1, 0, 1]),
])
def test_rotated_clipped_column_never_loses_a_hit_or_activates_a_hull_gap(states, active, blocked):
    current = captured(np.array(states)[:, None, None], active=active, ceiling=.312)
    session = provider(current)
    angle = .43
    rotation = Transform((1., -1., .5), (0., 0., math.sin(angle), math.cos(angle)))
    original = decode(baseline())
    result = session.build(current, original, 'model', rotation, owner_id=OWNER,
                           collision_margin_m=.015, vertical_collision_margin_m=.005)
    raster = _raster(result, current.volume, .312, (.015, .015, .005), session.events[-1]['boxes'])
    assert raster.ravel().tolist() == session.envelope.blocked.ravel().tolist() == blocked
    assert session.events[-1]['lost_cells'] == 0
    assert decode(result).world.collision_objects[:4] == original.world.collision_objects
    assert session.events[-1]['added_cells'] == sum(blocked) - int(session.envelope.closed.sum())
    if states == [0, 1, 1, 0]:
        assert session.events[-1]['unknown_below'] == session.events[-1]['unknown_above'] == 1


def _raster(snapshot, volume, ceiling, margins, count):
    """Undo the rigid transform and the single inflation at the CDR boundary."""
    from scipy.spatial.transform import Rotation

    scene = decode(snapshot)
    boxes = [obj for obj in scene.world.collision_objects if obj.id.startswith(COLUMN_PREFIX)]
    if len(boxes) != count or any(
            obj.id != f'{COLUMN_PREFIX}voxel-{i}' or obj.header.frame_id != 'world'
            or obj.operation != obj.ADD or len(obj.primitives) != 1 or len(obj.primitive_poses) != 1
            or obj.primitives[0].type != obj.primitives[0].BOX
            or obj.pose != type(obj.pose)() for i, obj in enumerate(boxes)):
        raise ValueError('STUDY_INVALID_MAP_OBJECT')
    cells = np.zeros(volume.dimensions_xyz[::-1], bool)
    if not boxes:
        return cells
    transform = snapshot.world_from_container
    poses = [obj.primitive_poses[0] for obj in boxes]
    positions = np.array([(p.position.x, p.position.y, p.position.z) for p in poses])
    rotations = np.array([(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                          for p in poses])
    local = Rotation.from_quat(transform.quaternion_xyzw).inv().apply(positions - transform.translation)
    half = np.array([obj.primitives[0].dimensions for obj in boxes]) / 2 - margins
    origin, step = volume.origin_container, volume.resolution_m
    low = np.rint((local - half - origin) / step).astype(int)
    high = np.rint((local + half - origin) / step).astype(int)
    at_ceiling = np.isclose((local + half)[:, 2], ceiling, rtol=0, atol=1e-9)
    high[at_ceiling, 2] = volume.dimensions_xyz[2]
    top = origin + high * step
    top[:, 2] = np.minimum(top[:, 2], ceiling)
    if (np.any(low < 0) or np.any(high > volume.dimensions_xyz) or np.any(high <= low)
            or not np.allclose(rotations, transform.quaternion_xyzw, rtol=0, atol=1e-9)
            or not np.allclose(local - half, origin + low * step, rtol=0, atol=1e-9)
            or not np.allclose(local + half, top, rtol=0, atol=1e-9)):
        raise ValueError('STUDY_MAP_BOX_OFF_GRID')
    for (x, y, z), (right, back, end) in zip(low, high):
        cells[z:end, y:back, x:right] = True
    return cells


def test_cdr_raster_and_audit_detect_a_moved_box_and_mismatched_producer_digest():
    current = captured([[[2, 1]]])
    session = provider(current)
    result = session.build(current, PlanningScene(), 'model', IDENTITY, owner_id=OWNER)
    scene = decode(result)
    scene.world.collision_objects[0].primitive_poses[0].position.x += .1
    report = dict(session.events[-1])
    changed = replace(result, scene_cdr=serialize_message(scene))
    actual = _raster(changed, current.volume, .1, (0.,)*3, 1)
    assert int((session.envelope.closed & ~actual).sum()) == 1
    report['blocked_sha256'] = hashlib.sha256(actual).hexdigest()
    with pytest.raises(ValueError, match='STUDY_MAP_COVERAGE_MISMATCH'):
        audit_scene(current, report)


@pytest.mark.parametrize('change', ['owner', 'revision', 'content', 'confirmation'])
def test_change_after_first_box_ends_session_even_on_reverting_to_old_key(change):
    current = captured([[[2]]])
    session = provider(current, .25)
    session.build(current, PlanningScene(), 'model', IDENTITY, owner_id=OWNER)
    session.phases(current, owner_id=OWNER, **phase_arguments())
    other = current
    if change == 'revision':
        other = captured([[[2]]], revision=2)
    if change == 'content':
        other = replace(current, volume=replace(current.volume, states=b'\x01'))
    if change == 'confirmation':
        other = replace(current, surface=replace(current.surface,
                        confirmation_json=current.surface.confirmation_json+b' '))
    with pytest.raises(ValueError, match='STUDY_MAP_CHANGED'):
        session.phases(other, owner_id='other' if change == 'owner' else OWNER, **phase_arguments())
    assert session.envelope is None
    with pytest.raises(ValueError, match='STUDY_MAP_CHANGED'):
        session.build(current, PlanningScene(), 'model', IDENTITY, owner_id=OWNER)


def test_phase_reuse_revalidation_and_changed_payload_do_not_leak():
    current = captured([[[2, 1, 2]]])
    session = provider(current, .25)
    args = (current, decode(baseline()), 'model', IDENTITY)
    base = session.build(*args, owner_id=OWNER)
    refresh = session.build(*args, stage='refresh', owner_id=OWNER)
    assert refresh is base and session.events[-1]['hit']
    inputs = phase_arguments()
    phases = session.phases(current, owner_id=OWNER, **inputs)
    assert session.phases(current, owner_id=OWNER, stage='revalidation', **inputs) is phases
    assert len({event['phase_key'] for event in session.events[-3:]}) == 3
    assert all(event['hit'] for event in session.events[-3:])
    original_map = [obj for obj in decode(base).world.collision_objects if obj.id.startswith(COLUMN_PREFIX)]
    from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
    from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
    changed = freeze_geometry((.3, .4, .25), (0., 0., .125), (1., 0., 0., 0.),
                              EnvelopeLimits(0., (0., 0., 0.), (0., 0.), 0.))
    second = dict(inputs, geometry=changed)
    updated = session.phases(current, owner_id=OWNER, **second)
    assert not session.events[-1]['hit'] and phases.digests != updated.digests
    for values, options in ((phases, inputs), (updated, second)):
        decoded = [decode(getattr(values, phase)) for phase in ('pick', 'carry', 'retreat')]
        validate_phase_payloads(decoded, **options)
        for scene in decoded:
            assert [obj for obj in scene.world.collision_objects if obj.id.startswith(COLUMN_PREFIX)] == original_map
    assert len({event['map_key'] for event in session.events}) == 1
    assert session.events[-1]['rebuilds'] == 0
    with pytest.raises(ValueError, match='INVALID_STUDY_PAYLOAD_ID'):
        session.phases(current, owner_id=OWNER, **dict(inputs, pickup_object_id=original_map[0].id))
    assert session.build(*args, stage='refresh', owner_id=OWNER) is base


def test_changed_world_model_and_transform_invalidate_before_replacement():
    current = captured([[[2]]])
    session = provider(current)
    scene = PlanningScene()
    first = session.build(current, scene, 'model', IDENTITY, owner_id=OWNER)
    scene.robot_state.joint_state.position = [.5]
    next_scene = session.build(current, scene, 'model', IDENTITY, owner_id=OWNER)
    assert next_scene != first and list(decode(next_scene).robot_state.joint_state.position) == [.5]
    assert session.events[-1]['rebuilds'] == 0
    session.build(current, scene, 'second', IDENTITY, owner_id=OWNER)
    session.build(current, scene, 'second', replace(IDENTITY, translation=(0., 0., 1.)), owner_id=OWNER)
    assert len({event['map_key'] for event in session.events}) == 3
    assert len({event['phase_key'] for event in session.events}) == 4
    with pytest.raises(ValueError, match='margin'):
        session.build(current, scene, 'second', IDENTITY, collision_margin_m=-1., owner_id=OWNER)
    with pytest.raises(ValueError, match='STUDY_BASELINE_REQUIRED'):
        session.phases(current, owner_id=OWNER, **phase_arguments())


def test_published_cargo_retains_exact_composite_policy():
    from test_settled_geometry_qualification import fixture
    from luggage_planning.placement_prior.cargo_scene import collision_object
    previous, observed, _, _ = fixture()
    current = captured(np.zeros((10, 10, 10)), volume=observed.volume)
    scene = PlanningScene()
    cargo = collision_object(previous.transformed('world', IDENTITY.translation, IDENTITY.quaternion_xyzw))
    scene.world.collision_objects = [cargo]
    session = provider(current)
    result = session.build(current, scene, 'model', IDENTITY, owner_id=OWNER)
    assert session.envelope is None and session.events[-1]['path'] == 'exact_cargo'
    assert session.events[-1]['lost_cells'] == session.events[-1]['added_cells'] == 0
    assert decode(result).world.collision_objects[0] == cargo


def test_owned_payload_and_measured_height_cannot_be_inferred_from_world_names():
    current = captured([[[2]]])
    args = (current, decode(baseline()), 'model', IDENTITY)
    session = StudySceneProvider(current, owner_id=OWNER, envelope_height_m=.25)
    session.build(*args, owner_id=OWNER)
    with pytest.raises(ValueError, match='STUDY_PAYLOAD_NOT_OWNED'):
        session.phases(current, owner_id=OWNER, **dict(phase_arguments(), pickup_object_id='container'))
    session = provider(current, .24)
    session.build(*args, owner_id=OWNER)
    with pytest.raises(ValueError, match='STUDY_PAYLOAD_HEIGHT_MISMATCH'):
        session.phases(current, owner_id=OWNER, **phase_arguments())


def test_baseline_reuse_compares_nested_world_acm_and_joint_fields():
    current = captured([[[2]]])
    session = provider(current)
    scene = decode(baseline())

    def build(world):
        return session.build(replace(current), world, 'model', IDENTITY, owner_id=OWNER)

    initial = build(scene)
    assert build(decode(baseline())) is initial
    scene.robot_state.joint_state.header.stamp.nanosec = 1
    refreshed = build(scene)
    assert decode(refreshed).robot_state.joint_state.header.stamp.nanosec == 1
    assert decode(initial).robot_state.joint_state.header.stamp.nanosec == 0
    assert session.events[-1]['rebuilds'] == 0
    scene.allowed_collision_matrix.entry_values[0].enabled[0] = False
    assert not decode(build(scene)).allowed_collision_matrix.entry_values[0].enabled[0]
    scene.world.collision_objects[1].primitive_poses[0].position.x += 1.
    assert decode(build(scene)).world.collision_objects[1] == scene.world.collision_objects[1]
    assert session.events[-1]['rebuilds'] == 2


def test_joint_refresh_round_trip_preserves_cold_scene_identity():
    current = captured([[[2]]])
    session = provider(current)
    scene = PlanningScene()

    def build(second):
        scene.robot_state.joint_state.header.stamp.sec = second
        return session.build(current, scene, 'model', IDENTITY, owner_id=OWNER)

    first = build(0)
    changed = build(1)
    cold_changed = provider(current).build(current, scene, 'model', IDENTITY, owner_id=OWNER)
    restored = build(0)
    assert decode(first) == decode(restored)
    assert session.events[0]['phase_key'] == session.events[-1]['phase_key']
    assert session.events[-1]['rebuilds'] == 0
    assert first.identity == restored.identity
    assert changed.identity == cold_changed.identity != first.identity
    assert [event['scene_sha256'] for event in session.events] == [
        first.scene_content_hash, cold_changed.scene_content_hash, first.scene_content_hash]
