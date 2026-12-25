from copy import copy
import json

from luggage_msgs.srv import CheckPreparedOperationV3, RetainSuctionObservationV2
from moveit_msgs.srv import GetPlanningScene
import pytest
from rclpy.serialization import serialize_message
from uld_occ_observer.srv import GetSnapshot, ReadCargoGeometry, ReleaseSnapshot

from chain_records import decode_cdr
from luggage_planning.placement_prior.snapshot import proposal_scene_hash
from test_saturation_scene import execution


@pytest.fixture
def journal(execution):
    original = execution.scenes
    scenes = copy(original)
    rows = original.rows
    scenes.rows = [(name, dict(row)) for name, row in (
        rows[:50] + [rows[212], rows[308]] + rows[357:378] + [rows[544], rows[642], rows[740]]
        + rows[788:801] + [rows[962]] + rows[1001:1045] + rows[1105:1135])]
    payloads = {}

    def read(i):
        number = int(scenes.rows[i][1]['file'][:5])
        return payloads[number] if number in payloads else original._read(number)

    def edit(number, schema, change):
        raw = original._read(number)
        value = decode_cdr(raw, schema) if schema else json.loads(raw)
        change(value)
        payloads[number] = serialize_message(value) if schema else json.dumps(value).encode()

    scenes._read = read
    return scenes, edit


@pytest.mark.parametrize(('index', 'schema', 'field', 'value'), [
    (1105, CheckPreparedOperationV3.Request, 'policy_digest', '0'*64),
    (1106, CheckPreparedOperationV3.Response, 'current', False),
    (1107, RetainSuctionObservationV2.Request, 'request_id', 'other'),
    (1108, RetainSuctionObservationV2.Response, 'retained', False),
    (1109, GetSnapshot.Request, 'expected_epoch', 2),
    (1122, GetSnapshot.Request, 'max_age_ms', 99999),
    (1122, GetSnapshot.Request, 'exact_revision', True),
    (1122, GetSnapshot.Request, 'allow_stale', False),
    (1123, GetSnapshot.Response, 'handle', ''),
    (1123, GetSnapshot.Response, 'age_ns', -1),
    (1123, GetSnapshot.Response, 'status', 'STALE'),
    (1124, ReleaseSnapshot.Request, 'handle', 'foreign'),
    (1125, ReleaseSnapshot.Response, 'status', 'BUSY'),
])
def test_raw_current_source_requires_authorized_exchange(journal, index, schema, field, value):
    scenes, edit = journal
    edit(index, schema, lambda obj: setattr(obj, field, value))
    with pytest.raises(ValueError):
        scenes.validate_sources()


@pytest.mark.parametrize(('part', 'field', 'value'), [
    ('validity', 'state', 'INVALID'),
    ('validity', 'generation', 3),
    ('validity', 'epoch', 3),
    ('identity', 'config_digest', '0'*64),
    ('identity', 'geometry_hash', '0'*64),
    ('identity', 'observed_revision', 3933),
    ('identity', 'last_integrated_stamp_ns', 172499999999),
])
def test_second_lease_preserves_authority_and_progress(journal, part, field, value):
    scenes, edit = journal
    edit(1123, GetSnapshot.Response, lambda msg: setattr(getattr(msg, part), field, value))
    with pytest.raises(ValueError):
        scenes.validate_sources()


@pytest.mark.parametrize('revision,raw,valid', [(2746, False, False), (2746, True, False),
                                               (2777, True, True), (2782, False, True)])
def test_next_revision_compares_to_previous_check(journal, revision, raw, valid):
    scenes, edit = journal
    edit(1128, None, lambda row: row.update(current_revision=revision))
    if raw:
        edit(1123, GetSnapshot.Response, lambda msg: setattr(msg.identity, 'map_revision', revision))
    if valid:
        scenes.validate_sources()
    else:
        with pytest.raises(ValueError):
            scenes.validate_sources()


def test_following_capture_cannot_regress_after_valid_source_checks(journal, execution):
    scenes, edit = journal
    scenes.rows.extend(execution.scenes.rows[1174:1209])
    for number, schema in [(1175, GetSnapshot.Response), (1177, ReadCargoGeometry.Response)]:
        edit(number, schema, lambda msg: setattr(msg.identity, 'map_revision', 2777))
    edit(1208, None, lambda row: row.update(map_revision=2777))
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_BACKWARDS'):
        scenes.validate_sources()


def test_identical_handle_cannot_authorize_a_second_check(journal, execution):
    scenes, edit = journal
    handle = decode_cdr(execution.scenes._read(1110), GetSnapshot.Response).handle
    for number, schema in [(1123, GetSnapshot.Response), (1124, ReleaseSnapshot.Request)]:
        edit(number, schema, lambda msg: setattr(msg, 'handle', handle))
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_LEASE'):
        scenes.validate_sources()


@pytest.mark.parametrize('lost', [True, False])
def test_only_a_lost_page_can_restart_a_capture(journal, execution, lost):
    scenes, edit = journal
    original = execution.scenes
    start = original._prior('observer_get_snapshot_request', 835)
    release = original._prior('observer_release_request', 835)
    before = next(i for i, (_, r) in enumerate(scenes.rows) if r['file'].startswith('00962_'))
    scenes.rows[before:before] = original.rows[start:start+4] + original.rows[release:release+2] + original.rows[879:914]
    if lost:
        def expire(msg):
            empty = ReadCargoGeometry.Response(status='INVALID_OR_EXPIRED_HANDLE')
            for field in empty.get_fields_and_field_types():
                setattr(msg, field, getattr(empty, field))

        edit(start+3, ReadCargoGeometry.Response, expire)
        scenes.validate_sources()
    else:
        with pytest.raises(ValueError, match='CONTROLLER_SOURCE_RETRY'):
            scenes.validate_sources()


@pytest.mark.parametrize('case', ['same', 'negative_zero', 'mesh', 'slot', 'nonfinite'])
def test_world_key_preserves_mesh_and_producer_equality(execution, case):
    scenes = execution.scenes
    scene = decode_cdr(scenes._read(1127), GetPlanningScene.Response).scene
    container = next(o for o in scene.world.collision_objects if o.id == scenes.static.container_id)
    digest = proposal_scene_hash(scene)
    key = scenes._world_key(scene)
    assert proposal_scene_hash(scene) == digest
    if case == 'nonfinite':
        container.meshes[0].vertices[0].x = float('nan')
        with pytest.raises(ValueError):
            scenes._world_key(scene)
        return
    if case == 'negative_zero':
        assert container.pose.position.x == 0 or container.mesh_poses[0].position.x == 0
        pose = container.pose if container.pose.position.x == 0 else container.mesh_poses[0]
        pose.position.x = -pose.position.x
    elif case == 'mesh':
        container.meshes[0].vertices[0].x += 1e-9
    elif case == 'slot':
        scene.world.collision_objects.reverse()
    assert (scenes._world_key(scene) == key) is (case == 'same')
    assert (proposal_scene_hash(scene) == digest) is (case == 'same')


@pytest.mark.parametrize('case', ['pedestal', 'unreported', 'reported', 'joints', 'foreign', 'incomplete'])
def test_world_uses_admitted_capture_and_only_ignores_joint_samples(journal, case):
    scenes, edit = journal
    def mutate(response):
        scene = response.scene
        if case == 'pedestal':
            next(o for o in scene.world.collision_objects if o.id == 'robot_pedestal').pose.position.x += .1
        elif case == 'joints':
            scene.robot_state.joint_state.position[0] += .01
        elif case == 'foreign':
            scene.robot_state.joint_state.name[0] = 'foreign'
        else:
            scene.name += '_changed'

    if case == 'incomplete':
        edit(1126, GetPlanningScene.Request, lambda msg: setattr(msg.components, 'components', 0))
    else:
        edit(1127, GetPlanningScene.Response, mutate)
    if case in ('reported', 'pedestal'):
        edit(1128, None, lambda row: row.update(world_equal=False))
    if case in ('reported', 'joints'):
        scenes.validate_sources()
    else:
        with pytest.raises(ValueError):
            scenes.validate_sources()


@pytest.mark.parametrize('case', ['missing', 'duplicate', 'early', 'cross_dispatch', 'overlap', 'late_native',
                                  'after_verdict', 'missing_exchange'])
def test_source_check_order_and_async_release(journal, execution, case):
    scenes, _ = journal
    rows = scenes.rows
    ack = scenes._prior('observer_release_response', len(rows))
    if case == 'missing':
        rows.pop(ack)
    elif case == 'duplicate':
        rows.insert(ack, rows[ack])
    elif case == 'early':
        rows[ack][1]['monotonic_ns'] = rows[ack-1][1]['monotonic_ns']
    elif case == 'cross_dispatch':
        rows[ack+2][1]['written_monotonic_ns'] = rows[-5][1]['monotonic_ns']
    elif case == 'overlap':
        rows[ack][1]['written_monotonic_ns'] = rows[ack+1][1]['monotonic_ns'] + 1
    elif case == 'after_verdict':
        callback = rows.pop(ack)
        time = rows[ack+2][1]['written_monotonic_ns']
        callback[1].update(monotonic_ns=time+1, written_monotonic_ns=time+2)
        rows.insert(ack+3, callback)
    elif case == 'missing_exchange':
        del rows[ack-3:ack+3]
    else:
        rows.insert(ack, execution.scenes.rows[1100])
    if case in ('overlap', 'late_native', 'after_verdict'):
        scenes.validate_sources()
    else:
        with pytest.raises(ValueError):
            scenes.validate_sources()
