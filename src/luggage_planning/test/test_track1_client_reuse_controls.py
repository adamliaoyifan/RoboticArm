"""Behavioral controls for independent wire buffers and ACM fixed points."""
import array
import copy
import hashlib
from types import SimpleNamespace

import pytest
from rclpy.serialization import serialize_message, deserialize_message
from luggage_msgs.srv import PlanSnapshotJointPathV2, PlanSnapshotJointPathV3, RefineSnapshotToolTargetV2
from luggage_planning.joint_operation.scenes import _reset_payload_contacts, _validate_payload_contacts
from test_joint_operation_scenes import baseline
from moveit_msgs.msg import PlanningScene


@pytest.mark.parametrize('service', [PlanSnapshotJointPathV2, PlanSnapshotJointPathV3, RefineSnapshotToolTargetV2])
def test_byte_equivalence_and_independent_buffers(service):
    raw = bytes(range(256)) * 17
    before = service.Request(scene_cdr=list(raw))
    first = service.Request(scene_cdr=array.array('B', raw))
    second = service.Request(scene_cdr=array.array('B', raw))
    from luggage_planning.joint_operation.search_keys import exact_value
    decoded_list = deserialize_message(serialize_message(before), service.Request)
    decoded_array = deserialize_message(serialize_message(first), service.Request)
    assert exact_value(decoded_list) == exact_value(decoded_array)
    for decoded in (decoded_list, decoded_array):
        assert bytes(decoded.scene_cdr) == raw
        assert len(decoded.scene_cdr) == len(raw)
        assert hashlib.sha256(bytes(decoded.scene_cdr)).digest() == hashlib.sha256(raw).digest()
    first.scene_cdr[0] = 100
    assert bytes(second.scene_cdr) == raw
    assert bytes(before.scene_cdr) == raw


@pytest.mark.parametrize('change', ['none','payload_row','payload_column','default','unrelated','missing','shape'])
def test_acm_direct_check_matches_reset_fixed_point(change):
    scene = deserialize_message(baseline().scene_cdr, PlanningScene)
    _reset_payload_contacts(scene, 'pickup_box')
    acm = scene.allowed_collision_matrix
    index = acm.entry_names.index('pickup_box')
    if change == 'payload_row': acm.entry_values[index].enabled[1] = True
    if change == 'payload_column': acm.entry_values[1].enabled[index] = True
    if change == 'default': acm.default_entry_values[0] = True
    if change == 'unrelated': acm.entry_values[1].enabled[1] = True
    if change == 'missing': acm.entry_names[index] = 'other'
    if change == 'shape': acm.entry_values[0].enabled = []
    original = copy.deepcopy(acm)
    reference = SimpleNamespace(allowed_collision_matrix=copy.deepcopy(acm))
    try:
        _reset_payload_contacts(reference, 'pickup_box')
        expected = reference.allowed_collision_matrix == acm
    except ValueError:
        expected = False
    try:
        _validate_payload_contacts(acm, 'pickup_box')
        accepted = True
    except ValueError:
        accepted = False
    assert accepted == expected
    assert acm == original


def test_frozen_scene_readers_have_no_mutable_alias_and_accounted_storage():
    from luggage_planning.joint_operation.frozen_scene import FrozenScenes
    from luggage_planning.joint_operation.search_keys import exact_value
    owner = FrozenScenes()
    raw = baseline().scene_cdr
    first, second = owner.decode(raw), owner.decode(raw)
    assert exact_value(first) == exact_value(second)
    first.world.collision_objects[0].primitive_poses[0].position.x += .1
    first.allowed_collision_matrix.entry_values[0].enabled[0] = False
    assert exact_value(owner.decode(raw)) == exact_value(second)
    mutated = serialize_message(first)
    assert exact_value(owner.decode(mutated)) == exact_value(first)
    assert raw in owner.entries and mutated in owner.entries


def test_frozen_query_preserves_signed_zero_and_nested_order():
    from luggage_planning.joint_operation.frozen_scene import freeze, thaw
    from luggage_planning.joint_operation.search_keys import exact_value
    query = RefineSnapshotToolTargetV2.Request(scene_cdr=array.array('B', b'xyz'))
    query.world_from_tool.position.x = -0.
    query.world_from_tool.position.y = float.fromhex('0x1.0000000000001p0')
    frozen = freeze(query)
    left, right = thaw(frozen), thaw(frozen)
    assert exact_value(query) == exact_value(left) == exact_value(right)
    left.world_from_tool.position.x = 1.
    left.scene_cdr[0] = 0
    assert exact_value(query) == exact_value(right) == exact_value(thaw(frozen))


@pytest.mark.parametrize('change', ['none','world','frame','size','acm','default','attachment','signed_zero'])
def test_frozen_semantic_matches_original_and_observes_fields(change):
    from moveit_msgs.msg import AttachedCollisionObject
    from luggage_planning.joint_operation.frozen_scene import FrozenScenes
    from luggage_planning.joint_operation.scene_identity import SceneIdentity
    owner = FrozenScenes()
    raw = baseline().scene_cdr
    original = owner.semantic(raw)
    scene = deserialize_message(raw, PlanningScene)
    assert original == SceneIdentity().digest(scene)
    if change == 'world': scene.world.collision_objects[0].primitive_poses[0].position.x += .1
    if change == 'frame': scene.world.collision_objects[0].header.frame_id = 'other'
    if change == 'size': scene.world.collision_objects[0].primitives[0].dimensions[0] += .1
    if change == 'acm': scene.allowed_collision_matrix.entry_values[0].enabled[0] = False
    if change == 'default': scene.allowed_collision_matrix.default_entry_values[0] = False
    if change == 'attachment': scene.robot_state.attached_collision_objects = [AttachedCollisionObject()]
    if change == 'signed_zero': scene.world.collision_objects[0].primitive_poses[0].position.y = -0.
    changed = serialize_message(scene)
    assert owner.semantic(changed) == SceneIdentity().digest(scene)
    assert (owner.semantic(changed) == original) == (change == 'none')


def test_retained_templates_do_not_expand_accounting_into_scalar_nodes():
    from luggage_planning.joint_operation.frozen_scene import FrozenScenes, freeze, thaw
    from luggage_planning.joint_operation.event_memory import EventMemory
    from luggage_msgs.srv import CheckOperationLocalPhaseV1
    scene = deserialize_message(baseline().scene_cdr, PlanningScene)
    prototype = scene.world.collision_objects[0]
    scene.world.collision_objects = []
    for index in range(750):
        obj = copy.deepcopy(prototype)
        obj.id = 'obstacle-' + str(index)
        obj.primitive_poses[0].position.x = index * .001
        scene.world.collision_objects.append(obj)
    raw = serialize_message(scene)
    owner = FrozenScenes()
    owner.semantic(raw)
    templates = []
    for index in range(16):
        query = CheckOperationLocalPhaseV1.Request(request_id=str(index), scene=scene)
        image = freeze(query)
        assert thaw(image) == query
        templates.append(image)
    scan = EventMemory().measure((('owner', (owner.entries, owner.semantic_objects,
        owner.semantic_scenes)), ('templates', tuple(templates))))
    # This finite 750-obstacle/16-template workload must fit in 32 MiB; the
    # expanded-tree implementation indexed millions of nodes for this pattern.
    assert scan['bytes'] < 32 * 1024 * 1024
    assert scan['index_bytes'] < scan['payload_bytes']


def test_scene_owner_decodes_each_unique_bytes_once(monkeypatch):
    import rclpy.serialization
    from luggage_planning.joint_operation.frozen_scene import FrozenScenes
    original = rclpy.serialization.deserialize_message
    calls = []
    def counted(raw, cls):
        calls.append(raw)
        return original(raw, cls)
    owner = FrozenScenes()
    raw = baseline().scene_cdr
    monkeypatch.setattr(rclpy.serialization, 'deserialize_message', counted)
    for _ in range(3):
        owner.decode(raw)
        owner.semantic(raw)
    assert calls == [raw]


@pytest.mark.parametrize('origin', [(-.5, -.4), (-.35000000000000003, -.4)])
def test_frontier_scalar_events_preserve_candidate_bits_and_work(origin):
    import struct
    from test_frontier_cursor import eager_reference, drain
    from test_placement_frontier import fixture, geometry, slot
    from luggage_planning.joint_operation.placement_frontier import FrontierCursor
    surface, admission = fixture(origin=origin)
    surface['height'][3:18, 2:13] = .18000000000000002
    surface['state'][3:18, 2:13] = 'occupied'
    old = (slot('a', (-0., -.0, .59)), slot('b', (.1, .12, .79)))
    box = geometry(.13)
    expected = eager_reference(old, box, admission)
    admission.check = lambda *args, **kwargs: {'accepted': False}
    small, large = (FrontierCursor(old, box, admission) for _ in range(2))
    def bits(rows):
        return [(row.slot_id, struct.pack('!7d', *row.container_from_box.translation,
            *row.container_from_box.quaternion_xyzw)) for row in rows]
    assert bits(drain(small, work=1)) == bits(expected)
    assert bits(drain(large, work=10000)) == bits(expected)
    assert (small.work_count, small.raw_generated_count, small.admission_count) == (
        large.work_count, large.raw_generated_count, large.admission_count)


def test_owned_scene_encoding_avoids_decode_and_detaches_mutations(monkeypatch):
    import rclpy.serialization
    from luggage_planning.joint_operation.frozen_scene import (
        request_scenes, encode_scene, decode_scene, scene_semantic)
    from luggage_planning.joint_operation.scene_identity import SceneIdentity
    scene = deserialize_message(baseline().scene_cdr, PlanningScene)
    expected = copy.deepcopy(scene)
    def forbid_decode(*args):
        raise AssertionError('owned scene was already available before serialization')
    monkeypatch.setattr(rclpy.serialization, 'deserialize_message', forbid_decode)
    @request_scenes
    def check():
        raw = encode_scene(scene)
        before = scene_semantic(raw)
        assert before == SceneIdentity().digest(expected)
        scene.world.collision_objects[0].primitive_poses[0].position.x += .25
        changed = encode_scene(scene)
        assert before != scene_semantic(changed)
        assert decode_scene(raw) == expected
        assert decode_scene(changed) == scene
        reader = decode_scene(raw)
        reader.allowed_collision_matrix.entry_values[0].enabled[0] = False
        assert decode_scene(raw) == expected
    check()


@pytest.mark.parametrize('field', ['origin_ulp', 'margin_sign', 'release_gap_sign'])
def test_frontier_binding_detects_float_bits_hidden_by_repr_or_equality(field):
    import numpy as np
    from test_placement_frontier import fixture, geometry, slot
    from luggage_planning.joint_operation.placement_frontier import FrontierCursor
    surface, admission = fixture()
    surface['origin_local'] = np.array(surface['origin_local'])
    admission.margin = (.02, .02, 0.)
    admission.release_gap_m = 0.
    cursor = FrontierCursor((slot('old', (0., 0., .59)),), geometry(), admission)
    cursor.advance(work_limit=1)
    if field == 'origin_ulp':
        surface['origin_local'][0] = np.nextafter(surface['origin_local'][0], 0.)
    elif field == 'margin_sign':
        admission.margin = (.02, .02, -0.)
    else:
        admission.release_gap_m = -0.
    with pytest.raises(ValueError, match='CURSOR_SNAPSHOT_MISMATCH'):
        cursor.advance(work_limit=1)


@pytest.mark.parametrize('change', ['descriptor', 'geometry', 'yaw', 'height', 'gap', 'margin'])
def test_frontier_reuse_observes_complete_actual_inputs(change):
    import numpy as np
    from test_placement_frontier import fixture, geometry
    from luggage_planning.joint_operation.frontier_inputs import request_frontier_inputs, reuse_bounds
    from luggage_planning.joint_operation.placement_frontier import eroded_xy_bounds
    surface, _ = fixture()
    calls = []
    original = eroded_xy_bounds.__wrapped__
    @reuse_bounds
    def counted(*args, **kwargs):
        calls.append(1)
        return original(*args, **kwargs)
    @request_frontier_inputs
    def check():
        args = [copy.deepcopy(surface['geometry_descriptor']), geometry(), 0., .59, .04]
        options = dict(nominal_hull_margin_m=.05)
        first = counted(*args, **options)
        assert counted(*args, **options) is first and len(calls) == 1
        if change == 'descriptor': args[0]['length'] = np.nextafter(args[0]['length'], 2.)
        if change == 'geometry':
            object.__setattr__(args[1].conservative, 't_tcp_box_translation',
                (args[1].conservative.t_tcp_box_translation[0], -0., args[1].conservative.t_tcp_box_translation[2]))
        if change == 'yaw': args[2] = -0.
        if change == 'height': args[3] = np.nextafter(args[3], 1.)
        if change == 'gap': args[4] = np.nextafter(args[4], 1.)
        if change == 'margin': options['nominal_hull_margin_m'] = np.nextafter(.05, 1.)
        assert counted(*args, **options) == original(*args, **options)
        assert len(calls) == 2
    check()


def test_frontier_digest_reuse_rechecks_nested_geometry(monkeypatch):
    from test_placement_frontier import geometry
    from luggage_planning.joint_operation.frontier_inputs import request_frontier_inputs, attachment_digest
    box = geometry()
    cls = type(box)
    original = cls.digest
    calls = []
    def counted(value):
        calls.append(1)
        return original(value)
    monkeypatch.setattr(cls, 'digest', counted)
    @request_frontier_inputs
    def check():
        expected = original(box)
        assert attachment_digest(box) == attachment_digest(box) == expected
        assert len(calls) == 1
        object.__setattr__(box.conservative, 't_tcp_box_translation',
            (box.conservative.t_tcp_box_translation[0], -0., box.conservative.t_tcp_box_translation[2]))
        assert attachment_digest(box) == original(box)
        assert len(calls) == 2
    check()


def test_frontier_reuse_retention_is_bounded_and_charged():
    from test_placement_frontier import fixture, geometry
    from luggage_planning.joint_operation.frontier_inputs import (
        request_frontier_inputs, current_entries, attachment_digest)
    from luggage_planning.joint_operation.placement_frontier import eroded_xy_bounds
    from luggage_planning.joint_operation.event_memory import EventMemory
    from luggage_planning.joint_operation.memory_accounting import retained_size
    surface, _ = fixture()
    @request_frontier_inputs
    def check():
        roots = (('frontier_inputs', current_entries()),)
        memory = EventMemory()
        empty = memory.measure(roots)['payload_bytes']
        for i in range(300):
            box = geometry(i * .0001)
            attachment_digest(box)
            eroded_xy_bounds(surface['geometry_descriptor'], box, 0., .59, .04)
            scan = memory.measure(roots)
        owner, = current_entries()
        assert len(owner.bounds.entries) == len(owner.digests.entries) == 128
        assert owner.bounds.key_bytes <= 1024**2 and owner.digests.key_bytes <= 1024**2
        assert scan['payload_bytes'] > empty
        assert scan['payload_bytes'] == retained_size(roots[0][1])
        assert scan['bytes'] < 4 * 1024**2
    check()
    assert current_entries() == ()


def test_frontier_reuse_keeps_exact_candidate_stream_and_cancellation_work():
    import struct
    from test_placement_frontier import fixture, geometry, slot
    from test_frontier_cursor import drain
    from luggage_planning.joint_operation.frontier_inputs import request_frontier_inputs
    from luggage_planning.joint_operation.placement_frontier import FrontierCursor
    surface, admission = fixture()
    surface['height'][6:12, 4:9] = .18
    surface['state'][6:12, 4:9] = 'occupied'
    admission.check = lambda *args, **kwargs: {'accepted': False}
    box = geometry(.13)
    old = (slot('a', (0., 0., .59)), slot('b', (.1, .12, .79)))
    def run():
        cursor = FrontierCursor(old, box, admission)
        batch = cursor.advance(work_limit=7, stop_requested=lambda: cursor.work_count >= 3)
        assert batch.work_count == 3
        rows = drain(cursor, work=7)
        return ([(p.slot_id, struct.pack('!7d', *p.container_from_box.translation,
            *p.container_from_box.quaternion_xyzw)) for p in rows], cursor.work_count)
    expected = run()
    @request_frontier_inputs
    def check():
        assert run() == expected
        assert run() == expected  # Hot bounds must preserve every work event.
    check()


def test_frontier_cache_growth_reaches_the_session_memory_cap():
    from test_search_session import session_fixture
    from test_placement_frontier import geometry
    from luggage_planning.joint_operation.frontier_inputs import request_frontier_inputs, attachment_digest
    @request_frontier_inputs
    def check():
        session, _, _ = session_fixture(memory_mode='event', max_bytes=2147483648)
        before = session.memory_bytes
        for i in range(40):
            attachment_digest(geometry(i * .001))
        after = session.memory_bytes
        assert after > before + 30000
        # A finite smaller fixture cap proves the new roots cannot grow unseen.
        session.max_bytes = before + 1
        assert not session._fit()
        assert session.resource_reason == 'SESSION_RESOURCE_LIMIT'
    check()


def test_frontier_cache_skips_oversized_keys_and_resets_after_failure():
    from test_placement_frontier import fixture, geometry
    from luggage_planning.joint_operation.frontier_inputs import (
        request_frontier_inputs, current_entries, reuse_bounds)
    from luggage_planning.joint_operation.placement_frontier import eroded_xy_bounds
    surface, _ = fixture()
    descriptor = dict(surface['geometry_descriptor'], provenance_padding='x' * (1024**2))
    calls = []
    @reuse_bounds
    def counted(*args):
        calls.append(1)
        return eroded_xy_bounds.__wrapped__(*args)
    @request_frontier_inputs
    def check():
        box = geometry()
        expected = eroded_xy_bounds.__wrapped__(descriptor, box, 0., .59, .04)
        assert counted(descriptor, box, 0., .59, .04) == expected
        assert counted(descriptor, box, 0., .59, .04) == expected
        assert len(calls) == 2 and not current_entries()[0].bounds.entries
        raise RuntimeError('fixture request failed')
    with pytest.raises(RuntimeError, match='fixture request failed'):
        check()
    assert current_entries() == ()
