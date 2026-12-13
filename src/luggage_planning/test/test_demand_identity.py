"""Checker inputs, not object IDs or serialized padding, own witness identity."""
from dataclasses import replace
import pytest
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from luggage_planning.joint_operation.search_keys import RequestInputKeys
from luggage_planning.joint_operation.phase_endpoints import build_phase_query
from test_search_session import session_fixture
from test_joint_operation_target_geometry_prefilter import box


def test_identity_reuses_content_but_binds_snapshot_metadata():
    _, candidate, _ = session_fixture()
    keys = RequestInputKeys(identity_reuse=True)
    snapshot = candidate.scenes.pick
    key = keys.scene(snapshot)
    assert keys.scene(replace(snapshot)) == key
    assert keys.scene_decodes == 1
    for field, value in [('map_revision', snapshot.map_revision+1),
                         ('scene_revision', 'other'), ('surface_cdr', b'new')]:
        assert keys.scene(replace(snapshot, **{field:value})) != key
    assert keys.scene_decodes == 1
    changed = deserialize_message(snapshot.scene_cdr, PlanningScene)
    changed.world.collision_objects.append(box('obstacle'))
    assert keys.scene(replace(snapshot, scene_cdr=serialize_message(changed))) != key


def test_scene_message_observes_mutation_and_ignores_serialization_padding():
    keys = RequestInputKeys(identity_reuse=True)
    scene = PlanningScene()
    scene.world.collision_objects = [box('one')]
    before = keys.scene_message(scene)
    assert keys.scene_message(deserialize_message(serialize_message(scene), PlanningScene)) == before
    scene.world.collision_objects[0].primitives[0].dimensions[0] += .001
    assert keys.scene_message(scene) != before


@pytest.mark.parametrize('phase', ['PICK', 'PLACE'])
def test_phase_identity_does_not_change_checker_inputs(phase):
    _, candidate, _ = session_fixture()
    keys = RequestInputKeys(identity_reuse=True)
    old = build_phase_query(candidate, phase, request_id='test', budget_s=2.)
    new = build_phase_query(candidate, phase, request_id='test', budget_s=2., scene_identity=keys.scene_message)
    new.snapshot_id = old.snapshot_id
    assert new == old
    a = build_phase_query(candidate, phase, request_id='a', budget_s=2., scene_identity=keys.scene_message)
    b = build_phase_query(candidate, phase, request_id='b', budget_s=3., scene_identity=keys.scene_message)
    assert a.snapshot_id == b.snapshot_id
    changed = replace(candidate, place_entry=replace(candidate.place_entry,
        translation=tuple(x+.001 for x in candidate.place_entry.translation)))
    c = build_phase_query(changed, 'PLACE', request_id='c', budget_s=2., scene_identity=keys.scene_message)
    if phase == 'PLACE': assert c.snapshot_id != a.snapshot_id


def test_subtree_digest_eviction_preserves_identity_and_field_order():
    from luggage_planning.joint_operation.scene_identity import SceneIdentity
    from copy import deepcopy
    scene=PlanningScene();scene.world.collision_objects=[box('one'),box('two')]
    cache=SceneIdentity(max_bytes=1)
    original=cache.digest(scene)
    assert not cache.objects
    assert SceneIdentity().digest(scene)==original
    changed=deepcopy(scene);changed.world.collision_objects.reverse()
    assert cache.digest(changed)!=original
    changed=deepcopy(scene);changed.allowed_collision_matrix.entry_names=['new-rule']
    assert cache.digest(changed)!=original
