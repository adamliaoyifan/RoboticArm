"""Private phase composition: owned target only, envelope once, narrow ACM."""
import hashlib
import math

import pytest
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AllowedCollisionEntry, AttachedCollisionObject, CollisionObject, PlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from shape_msgs.msg import SolidPrimitive

from luggage_planning.joint_operation.scenes import (
    build_operation_scenes, owned_payload_diff, same_payload_object,
)
from luggage_planning.placement_prior.contracts import Snapshot, Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from test_joint_operation_contracts import example_plan


@pytest.mark.parametrize('change',['none','size','position','frame','extra_shape'])
def test_payload_geometry_survives_moveit_object_pose_round_trip_but_detects_changes(change):
    import copy
    expected=deserialize_message(compose(baseline()).pick.scene_cdr,PlanningScene).world.collision_objects
    expected=next(o for o in expected if o.id=='pickup_box')
    actual=copy.deepcopy(expected)
    actual.pose=copy.deepcopy(actual.primitive_poses[0])
    actual.primitive_poses=[Pose()]
    actual.primitive_poses[0].orientation.w=1.
    for name in ('x','y','z','w'):
        setattr(actual.pose.orientation,name,-getattr(actual.pose.orientation,name))
    if change=='size':actual.primitives[0].dimensions[0]+=.001
    elif change=='position':actual.pose.position.x+=.001
    elif change=='frame':actual.header.frame_id='container_link'
    elif change=='extra_shape':actual.primitives.append(copy.deepcopy(actual.primitives[0]))
    assert same_payload_object(actual,expected)==(change=='none')


@pytest.mark.parametrize('before,after',[
    ('absent','pick'),('pick','pick'),('pick','carry'),('carry','carry'),('carry','retreat')])
def test_live_phase_diff_removes_only_present_payload_and_keeps_other_objects(before,after):
    phases=compose(baseline())
    desired=deserialize_message(phases.for_phase(after).scene_cdr,PlanningScene)
    live=deserialize_message(baseline().scene_cdr,PlanningScene) if before=='absent' else deserialize_message(
        phases.for_phase(before).scene_cdr,PlanningScene)
    if before=='absent':live.world.collision_objects=[obj for obj in live.world.collision_objects if obj.id!='pickup_box']
    diff=owned_payload_diff(live,desired,'pickup_box')
    assert diff.is_diff and diff.robot_state.is_diff
    assert all(obj.id=='pickup_box' for obj in diff.world.collision_objects)
    assert all(obj.object.id=='pickup_box' for obj in diff.robot_state.attached_collision_objects)
    world_removes=[obj for obj in diff.world.collision_objects if obj.operation==CollisionObject.REMOVE]
    detach=[obj for obj in diff.robot_state.attached_collision_objects
            if obj.object.operation==CollisionObject.REMOVE]
    assert bool(world_removes)==(before=='pick' and after=='carry')
    assert bool(detach)==(before=='carry' and after=='retreat')
    assert diff.allowed_collision_matrix==desired.allowed_collision_matrix


def baseline():
    scene = PlanningScene()
    scene.robot_model_name = 'fixture'
    for name in ('pickup_box', 'pickup_box_neighbor', 'container', 'robot_pedestal'):
        obj = CollisionObject()
        obj.id, obj.header.frame_id, obj.operation = name, 'world', CollisionObject.ADD
        pose = Pose()
        pose.orientation.w, pose.position.x = 1., 2.
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.1]*3)]
        obj.primitive_poses = [pose]
        scene.world.collision_objects.append(obj)
    scene.allowed_collision_matrix.entry_names = ['pickup_box', 'container', 'elfin_base', 'robot_pedestal']
    scene.allowed_collision_matrix.entry_values = [AllowedCollisionEntry(enabled=row) for row in (
        [True, True, False, False], [True, False, False, False],
        [False, False, False, True], [False, False, True, False])]
    scene.allowed_collision_matrix.default_entry_names = ['pickup_box']
    scene.allowed_collision_matrix.default_entry_values = [True]
    scene.link_padding = []
    return Snapshot('scene', 7, 'hull', 'model', Transform((0., 0., 0.), (0., 0., 0., 1.)),
                    b'measured-surface', serialize_message(scene))


def compose(snapshot, geometry=None):
    plan = example_plan()
    return build_operation_scenes(snapshot, pickup_object_id='pickup_box',
        geometry=geometry or plan.predicted_attachment, world_from_pick_box=plan.world_from_pick_box,
        world_from_settled_box=plan.world_from_settled_box)


def test_box_changes_world_to_attachment_to_settled_world_without_owner_mutation():
    source = baseline()
    before = bytes(source.scene_cdr)
    result = compose(source)
    assert result.base_identity == source.identity
    assert source.scene_cdr == before
    for phase in ('pick', 'carry', 'retreat'):
        snapshot = result.for_phase(phase)
        scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
        assert not scene.is_diff and not scene.robot_state.is_diff
        assert snapshot.surface_cdr == source.surface_cdr
        assert snapshot.identity != source.identity
        assert snapshot.scene_content_hash == hashlib.sha256(snapshot.scene_cdr).hexdigest()
        objects = {obj.id: obj for obj in scene.world.collision_objects}
        assert {'pickup_box_neighbor', 'container', 'robot_pedestal'} <= objects.keys()
        assert objects['pickup_box_neighbor'].primitive_poses[0].position.x == 2.
        if phase == 'carry':
            assert 'pickup_box' not in objects
            attachment, = scene.robot_state.attached_collision_objects
            assert attachment.object.id == 'pickup_box'
            assert attachment.link_name == 'suction_contact_frame'
            assert set(attachment.touch_links) == {'suction_panel', 'suction_contact_frame'}
        else:
            assert not scene.robot_state.attached_collision_objects
            pose = objects['pickup_box'].primitive_poses[0]
            expected = example_plan().world_from_pick_box if phase == 'pick' else example_plan().world_from_settled_box
            # Zero uncertainty retains the measured oriented cuboid.
            assert (pose.position.x, pose.position.y, pose.position.z) == pytest.approx(expected.translation, abs=1e-10)
        acm = scene.allowed_collision_matrix
        def allowed(a, b): return acm.entry_values[acm.entry_names.index(a)].enabled[acm.entry_names.index(b)]
        assert not allowed('pickup_box', 'container')
        assert allowed('pickup_box', 'suction_panel')
        assert allowed('elfin_base', 'robot_pedestal')  # unrelated declared structure survives
        assert not acm.default_entry_values[acm.default_entry_names.index('pickup_box')]


def test_conservative_geometry_is_transformed_once_and_contact_face_preserved():
    plan = example_plan()
    original = plan.predicted_attachment
    grown = freeze_geometry(original.measured_dimensions_wdh, original.t_tool_box_translation,
        original.t_tool_box_quaternion_xyzw, EnvelopeLimits(5., (.1, .1, .1), (0., 0.), .005))
    result = compose(baseline(), grown)
    for phase in ('pick', 'retreat'):
        scene = deserialize_message(result.for_phase(phase).scene_cdr, PlanningScene)
        box = next(o for o in scene.world.collision_objects if o.id == 'pickup_box')
        assert tuple(box.primitives[0].dimensions) == grown.conservative.dimensions_wdh
        nominal = plan.world_from_pick_box if phase == 'pick' else plan.world_from_settled_box
        xyz, _ = grown.conservative_pose_at_box(nominal.translation, nominal.quaternion_xyzw)
        p = box.primitive_poses[0].position
        assert (p.x, p.y, p.z) == xyz
        assert xyz != nominal.translation  # away-from-contact growth shifts centre


def test_tilted_phase_geometry_preserves_full_pose_and_rejects_flattening():
    from luggage_planning.joint_operation.scenes import validate_phase_payloads

    plan = example_plan()
    geometry = freeze_geometry((.5, .3, .2), (.08, -.03, .1),
        (math.cos(.02), 0., 0., math.sin(.02)),
        EnvelopeLimits(5., (.1, .1, .1), (.01, .02), .005))
    result = compose(baseline(), geometry)
    scenes = [deserialize_message(result.for_phase(phase).scene_cdr, PlanningScene)
              for phase in ('pick', 'carry', 'retreat')]
    arguments = dict(pickup_object_id='pickup_box', geometry=geometry,
        world_from_pick_box=plan.world_from_pick_box,
        world_from_settled_box=plan.world_from_settled_box)
    validate_phase_payloads(scenes, **arguments)
    for scene, nominal in ((scenes[0], plan.world_from_pick_box),
                           (scenes[2], plan.world_from_settled_box)):
        obj = next(o for o in scene.world.collision_objects if o.id == 'pickup_box')
        pose = obj.primitive_poses[0]
        expected = geometry.conservative_pose_at_box(nominal.translation, nominal.quaternion_xyzw)
        assert (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w) == expected[1]
        assert tuple(obj.primitives[0].dimensions) == geometry.conservative.dimensions_wdh
    obj = next(o for o in scenes[2].world.collision_objects if o.id == 'pickup_box')
    q = obj.primitive_poses[0].orientation
    q.x, q.y, q.z, q.w = plan.world_from_settled_box.quaternion_xyzw
    with pytest.raises(ValueError, match='exact predicted box'):
        validate_phase_payloads(scenes, **arguments)


@pytest.mark.parametrize('kind', ['scene_diff', 'state_diff', 'attached', 'bad_acm'])
def test_incomplete_or_already_loaded_baseline_refuses(kind):
    source = baseline()
    scene = deserialize_message(source.scene_cdr, PlanningScene)
    if kind == 'scene_diff': scene.is_diff = True
    elif kind == 'state_diff': scene.robot_state.is_diff = True
    elif kind == 'attached': scene.robot_state.attached_collision_objects = [AttachedCollisionObject()]
    else: scene.allowed_collision_matrix.entry_values = []
    from dataclasses import replace
    with pytest.raises(ValueError):
        compose(replace(source, scene_cdr=serialize_message(scene)))


def test_retained_phase_bytes_and_nonowned_scene_survive_later_composition():
    """Scene composition preserves data beyond the owned payload containers."""
    from dataclasses import replace
    from geometry_msgs.msg import Point, TransformStamped
    from moveit_msgs.msg import LinkPadding, LinkScale, ObjectColor
    from shape_msgs.msg import Mesh, MeshTriangle

    source = baseline()
    decoded = deserialize_message(source.scene_cdr, PlanningScene)
    neighbour = decoded.world.collision_objects[1]
    neighbour.meshes = [Mesh(vertices=[Point(x=0.), Point(x=.2), Point(y=.3)],
                            triangles=[MeshTriangle(vertex_indices=[0, 1, 2])])]
    neighbour.mesh_poses = [Pose()]
    neighbour.mesh_poses[0].orientation.w = 1.
    decoded.world.octomap.octomap.id = 'OcTree'
    decoded.world.octomap.octomap.resolution = .02
    decoded.world.octomap.octomap.data = [1, -2, 3]
    decoded.robot_state.joint_state.name = ['joint1']
    decoded.robot_state.joint_state.position = [.7]
    decoded.link_padding = [LinkPadding(link_name='camera', padding=.02)]
    decoded.link_scale = [LinkScale(link_name='camera', scale=1.01)]
    frame = TransformStamped(child_frame_id='fixture')
    frame.transform.rotation.w = 1.
    decoded.fixed_frame_transforms = [frame]
    decoded.object_colors = [ObjectColor(id='pickup_box_neighbor')]
    source = replace(source, scene_cdr=serialize_message(decoded))
    original = bytes(source.scene_cdr)
    result = compose(source)
    retained = tuple(result.for_phase(p).scene_cdr for p in ('pick', 'carry', 'retreat'))
    geometry = example_plan().predicted_attachment
    changed = freeze_geometry(geometry.measured_dimensions_wdh,
        geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw,
        EnvelopeLimits(5., (.1, .1, .1), (.01, .02), .005))
    later = compose(source, changed)
    assert source.scene_cdr == original
    assert tuple(result.for_phase(p).scene_cdr for p in ('pick', 'carry', 'retreat')) == retained
    for phase in ('pick', 'carry', 'retreat'):
        value = deserialize_message(result.for_phase(phase).scene_cdr, PlanningScene)
        assert value.world.octomap == decoded.world.octomap
        assert value.robot_state.joint_state == decoded.robot_state.joint_state
        for field in ('link_padding', 'link_scale', 'fixed_frame_transforms', 'object_colors'):
            assert getattr(value, field) == getattr(decoded, field)
        original_other = [obj for obj in decoded.world.collision_objects if obj.id != 'pickup_box']
        actual_other = [obj for obj in value.world.collision_objects if obj.id != 'pickup_box']
        assert actual_other == original_other
        later_value = deserialize_message(later.for_phase(phase).scene_cdr, PlanningScene)
        assert later_value != value
        # Mutating a decoded consumer copy cannot mutate any retained snapshot.
        value.world.collision_objects.clear()
        value.robot_state.attached_collision_objects.clear()
        assert result.for_phase(phase).scene_cdr == retained[('pick', 'carry', 'retreat').index(phase)]


def test_execution_baseline_keeps_live_and_unrelated_attachments_isolated():
    from luggage_planning.joint_operation.scenes import execution_baseline
    carry = compose(baseline()).carry
    live = deserialize_message(carry.scene_cdr, PlanningScene)
    extra = AttachedCollisionObject(object=CollisionObject(id='external'))
    live.robot_state.attached_collision_objects.append(extra)
    captured = execution_baseline(carry, live, 'pickup_box')
    assert [o.object.id for o in live.robot_state.attached_collision_objects] == ['pickup_box', 'external']
    extra.object.id = 'changed'
    live.world.collision_objects.clear()
    decoded = deserialize_message(captured.scene_cdr, PlanningScene)
    assert [o.object.id for o in decoded.robot_state.attached_collision_objects] == ['external']
    assert decoded.world.collision_objects
    with pytest.raises(ValueError, match='full unloaded baseline'):
        compose(captured)


@pytest.mark.parametrize('phase', ['pick', 'carry', 'retreat'])
def test_revalidation_owns_independent_messages_matching_phase_snapshots(phase):
    from luggage_planning.joint_operation.scenes import PHASES, revalidation_scenes
    plan = example_plan()
    original = compose(baseline())
    current = original.for_phase(phase)
    phases, messages = revalidation_scenes(current, pickup_object_id='pickup_box',
        geometry=plan.predicted_attachment, world_from_pick_box=plan.world_from_pick_box,
        world_from_settled_box=plan.world_from_settled_box)
    assert messages == [deserialize_message(phases.for_phase(p).scene_cdr, PlanningScene) for p in PHASES]
    expected = [deserialize_message(original.for_phase(p).scene_cdr, PlanningScene) for p in PHASES]
    assert messages == expected
    messages[-1].allowed_collision_matrix.entry_names.clear()
    messages[-1].world.collision_objects[0].id = 'different'
    messages[-1].robot_state.joint_state.name.append('unexpected')
    assert messages[:2] == expected[:2]
    assert deserialize_message(current.scene_cdr, PlanningScene) == expected[PHASES.index(phase)]


def test_revalidation_never_discards_an_unrelated_attachment():
    from dataclasses import replace
    from luggage_planning.joint_operation.scenes import revalidation_scenes
    plan = example_plan()
    current = compose(baseline()).carry
    live = deserialize_message(current.scene_cdr, PlanningScene)
    live.robot_state.attached_collision_objects[0].object.id = 'foreign'
    with pytest.raises(ValueError, match='unloaded baseline'):
        revalidation_scenes(replace(current, scene_cdr=serialize_message(live)),
            pickup_object_id='pickup_box', geometry=plan.predicted_attachment,
            world_from_pick_box=plan.world_from_pick_box,
            world_from_settled_box=plan.world_from_settled_box)
