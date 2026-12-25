from copy import copy
from hashlib import sha256
import json

from moveit_msgs.msg import PlanningScene
import pytest
from rclpy.serialization import serialize_message

from chain_records import decode_cdr, read_payload
from chain_scene import bounded_recording
from chain_suffix import SuffixReplay
from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.srv import ValidateRouteV2
from test_saturation_elevation import R01


@pytest.fixture(scope='module')
def execution():
    if not R01.is_dir():
        pytest.skip('R01 diagnostics not installed')
    folder = min((R01/'execution').iterdir())
    rows = json.loads((folder/'manifest.json').read_bytes())['records']
    goal = decode_cdr(read_payload(folder, rows[0]), ExecuteJointOperationV2.Goal)
    profile = json.loads((R01/'launch.json').read_bytes())['resolved']
    return SuffixReplay(folder, goal.plan, profile, rows)


@pytest.fixture
def admission(execution):
    scenes = copy(execution.scenes)
    request = decode_cdr(scenes._read(178), ValidateRouteV2.Request)
    decision = json.loads(scenes._read(193))

    def validate(reused=False):
        scenes.suffix(decision, scenes.rows[193][1]['monotonic_ns'], request, scenes.rows[178][1],
                      execution.issued.predicted_attachment, reused)

    return scenes, request, validate


def test_same_snapshot_cannot_issue_two_motion_admissions(admission):
    _, _, validate = admission
    validate()
    with pytest.raises(ValueError, match='CONTROLLER_SCENE_CAPTURE'):
        validate()


@pytest.mark.parametrize('fault', ['remove_all', 'remove_one', 'move_cell', 'pedestal', 'seed'])
def test_native_request_must_reconstruct_every_phase(admission, fault):
    _, request, validate = admission
    for scene in request.load_state_scenes:
        objects = scene.world.collision_objects
        obstacles = [obj for obj in objects if obj.id.startswith('placement-prior-occ-')]
        assert len(obstacles) == 1860
        if fault == 'remove_all':
            scene.world.collision_objects = [obj for obj in objects if not obj.id.startswith('placement-prior-occ-')]
        elif fault == 'remove_one':
            objects.remove(obstacles[0])
        elif fault == 'move_cell':
            obstacles[0].primitive_poses[0].position.z += .001
        elif fault == 'pedestal':
            next(obj for obj in objects if obj.id == 'robot_pedestal').primitive_poses[0].position.z += .1
        else:
            scene.robot_state.joint_state.position[0] += .01
    with pytest.raises(ValueError, match='CONTROLLER_COLLISION_SCENE'):
        validate()


@pytest.mark.parametrize('move_object', [False, True])
def test_reuse_only_ignores_independent_joint_seed(admission, move_object):
    _, request, validate = admission
    scene = request.load_state_scenes[0]
    scene.robot_state.joint_state.position[0] += .01
    if move_object:
        scene.world.collision_objects[0].pose.position.x += .01
        with pytest.raises(ValueError, match='CONTROLLER_REUSED_SCENE'):
            validate(reused=True)
    else:
        validate(reused=True)


def test_source_must_refer_to_the_accepted_snapshot(admission, monkeypatch):
    scenes, _, validate = admission
    read = scenes._read
    receipt = json.loads(read(177))
    receipt['map_source']['map_revision'] -= 1
    monkeypatch.setattr(scenes, '_read', lambda i: json.dumps(receipt).encode() if i == 177 else read(i))
    with pytest.raises(ValueError, match='CONTROLLER_SCENE_BINDING'):
        validate()


def test_scene_must_be_captured_with_the_observer_pages(admission, monkeypatch):
    scenes, _, validate = admission
    rows = scenes.rows.copy()
    rows[162] = rows[161]
    monkeypatch.setattr(scenes, 'rows', rows)
    with pytest.raises(ValueError, match='CONTROLLER_SCENE_ORDER'):
        validate()


@pytest.mark.parametrize(('change', 'reason'), [
    ('none', None),
    ('knots', 'CONTROLLER_VIEW_ULD'),
    ('limits', 'CONTROLLER_VIEW_SOURCE'),
    ('connection', 'CONTROLLER_VIEW_PATH'),
    ('scene', 'CONTROLLER_VIEW_SCENE'),
])
def test_observation_uses_the_credited_map_and_connector(execution, change, reason):
    scenes = execution.scenes
    request = decode_cdr(scenes._read(1057), ValidateRouteV2.Request)
    if change == 'knots':
        request.legs[0].knots.points[1].positions[1] += .01
    elif change == 'limits':
        request.joint_velocity_limits[0] += .1
    elif change == 'connection':
        request.request_id += ':corridor'
    elif change == 'scene':
        request.load_state_scenes[0].world.collision_objects.pop()
    row = scenes.rows[1057][1]
    if reason:
        with pytest.raises(ValueError, match=reason):
            execution.check_view(row, request)
    else:
        execution.check_view(row, request)


@pytest.mark.parametrize('flag,count,bounded', [
    (False, 50, True), (True, None, False), (True, 50, False), (False, None, False), (False, True, False)])
def test_only_a_bounded_world_can_use_the_archived_scene_format(tmp_path, flag, count, bounded):
    execution = tmp_path/'operation/execution/first'
    assert not bounded_recording(execution)
    hello = dict(solver='mujoco', bodies=50)
    manifest = dict(engine='mujoco', box_count=count)
    if flag:
        hello['until_saturation'] = True
    (tmp_path/'hello.json').write_text(json.dumps(hello))
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))
    assert bounded_recording(execution) is bounded
    manifest['until_saturation'] = True
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))
    assert not bounded_recording(execution)


@pytest.mark.parametrize(('change', 'reason'), [
    ('current', None),
    ('missing', 'CONTROLLER_VIEW_PROPOSAL_CAPTURE'),
    ('original_native', 'CONTROLLER_VIEW_SCENE_DIGEST'),
    ('late_scene', 'CONTROLLER_VIEW_PROPOSAL_ORDER'),
    ('changed_scene', 'CONTROLLER_VIEW_PROPOSAL_CAPTURE'),
])
def test_uncapped_view_uses_exact_proposal_bytes(execution, change, reason, monkeypatch):
    monkeypatch.setattr('chain_scene.bounded_recording', lambda folder: False)
    scenes = copy(execution.scenes)
    read = execution.scenes._read
    raw = read(1073)
    native = decode_cdr(read(1057), ValidateRouteV2.Request)
    if change != 'original_native':
        native.scene_digest = sha256(raw).hexdigest()
    if change == 'changed_scene':
        scene = decode_cdr(raw, PlanningScene)
        scene.world.collision_objects.pop()
        raw = serialize_message(scene)
    scenes.rows = scenes.rows.copy()
    if change != 'missing':
        begin = scenes.rows[1048][1]['written_monotonic_ns']+1
        end = scenes.rows[1049][1]['monotonic_ns'] if change == 'late_scene' else begin+1
        scenes.rows.insert(1049, ('explore_proposal_scene.cdr',
                                  dict(monotonic_ns=begin, written_monotonic_ns=end)))
        scenes._read = lambda i: raw if i == 1049 else read(i-int(i > 1049))
    i = 1057 + int(change != 'missing')
    row = dict(scenes.rows[i][1], file=f'{i:05d}_explore_native_request.gz')
    if reason:
        with pytest.raises(ValueError, match=reason):
            scenes.view(row, native, execution.limits)
    else:
        assert scenes.view(row, native, execution.limits) == json.loads(read(1056))['proof']['expires']


@pytest.mark.parametrize('change', ['current', 'prior_read', 'old_acquisition', 'empty', 'too_early'])
def test_later_observation_uses_the_last_fresh_acquisition(execution, change):
    scenes = copy(execution.scenes)
    read = scenes._read
    first = json.loads(read(1046))
    latest = json.loads(read(1209))
    assert scenes._view_snapshot(1049)[0].map_revision == 2711
    if change == 'prior_read':
        latest['captures'][:0] = first['captures']
    elif change == 'old_acquisition':
        latest = first
    elif change == 'empty':
        latest['captures'].clear()
    elif change == 'too_early':
        latest['settled_stamp_ns'] = latest['captures'][-1]['source']['last_integrated_stamp_ns'] + 1
    scenes._read = lambda i: json.dumps(latest).encode() if i == 1209 else read(i)
    if change in ('current', 'prior_read'):
        assert scenes._view_snapshot(1212)[0].map_revision == 3456
    else:
        with pytest.raises(ValueError, match='TOP_LEASE_SOURCE|CONTROLLER_VIEW_ACQUISITION'):
            scenes._view_snapshot(1212)


@pytest.fixture(scope='module')
def refreshed(execution):
    scenes = execution.scenes
    latest, _ = scenes._view_snapshot(1212)
    assert latest.map_revision == 3456
    start = scenes._prior('observer_get_snapshot_request', 1208)
    rows = scenes.rows[:1056] + scenes.rows[start:1209]
    return rows, latest.scene_cdr


@pytest.mark.parametrize(('change', 'expected'), [
    ('current', None),
    ('prior_proof', 'CONTROLLER_VIEW_PIN'),
    ('empty_pin', 'CONTROLLER_VIEW_PIN'),
    ('missing', 'CONTROLLER_VIEW_REFRESH'),
    ('duplicate', 'CONTROLLER_VIEW_REFRESH'),
    ('early', 'CONTROLLER_VIEW_REFRESH'),
    ('late', 'CONTROLLER_VIEW_REFRESH'),
    ('old_scene_and_pin', 'CONTROLLER_VIEW_REFRESH'),
    ('missing_obstacle', 'CONTROLLER_VIEW_REFRESH'),
    ('stale_native', 'CONTROLLER_VIEW_SCENE'),
    ('prior_native_digest', 'CONTROLLER_VIEW_SCENE_DIGEST'),
])
def test_retry_requires_the_refreshed_lease_scene_and_proof(execution, refreshed, change, expected):
    prefix, raw = refreshed
    scenes = copy(execution.scenes)
    read = scenes._read
    native = decode_cdr(read(1057), ValidateRouteV2.Request)
    evidence = json.loads(read(1056))
    proof = evidence['proof']
    current = decode_cdr(raw, PlanningScene)
    if change != 'stale_native':
        native.load_state_scenes = [current]
    if change == 'old_scene_and_pin':
        raw = read(1073)
    elif change == 'missing_obstacle':
        current.world.collision_objects.pop()
        raw = serialize_message(current)
    if change != 'prior_proof':
        proof['binding']['scene_sha256'] = '0'*64 if change == 'empty_pin' else sha256(raw).hexdigest()
    if change != 'prior_native_digest':
        native.scene_digest = sha256(raw).hexdigest()

    scenes.rows = list(prefix)
    done = prefix[-1][1]['written_monotonic_ns']
    delta = done + 10**6 - execution.scenes.rows[1056][1]['monotonic_ns']
    proof['expires'] += delta / 10**9
    payloads = {}
    for offset in range({'missing': 0, 'duplicate': 2}.get(change, 1)):
        payloads[len(scenes.rows)] = raw
        scenes.rows.append(('explore_refresh_scene.cdr', dict(
            monotonic_ns=done - 1 if change == 'early' else done + 10 + offset*100,
            written_monotonic_ns=done + 10**6 + 1 if change == 'late' else done + 20 + offset*100)))
    payloads[len(scenes.rows)] = json.dumps(evidence).encode()
    for name, header in execution.scenes.rows[1056:1058]:
        row = dict(header, file=f'{len(scenes.rows):05d}_{name}.gz')
        for key in ('monotonic_ns', 'written_monotonic_ns'):
            row[key] += delta
        scenes.rows.append((name, row))
    scenes._read = lambda i: payloads[i] if i in payloads else read_payload(scenes.folder, scenes.rows[i][1])
    if expected:
        with pytest.raises(ValueError, match=expected):
            scenes.view(row, native, execution.limits)
    else:
        assert scenes.view(row, native, execution.limits) == proof['expires']


@pytest.mark.parametrize('fault', ['before_proposal', 'after_dispatch', 'pending_write', 'reversed'])
def test_view_proof_write_precedes_native_request(execution, fault):
    scenes = copy(execution.scenes)
    scenes.rows = scenes.rows.copy()
    label, header = scenes.rows[1056]
    proof = header.copy()
    scenes.rows[1056] = label, proof
    row = scenes.rows[1057][1]
    if fault == 'before_proposal':
        proof['monotonic_ns'] = scenes.rows[1049][1]['monotonic_ns'] - 1
    elif fault == 'after_dispatch':
        proof['monotonic_ns'] = scenes.rows[1130][1]['written_monotonic_ns'] + 1
        proof['written_monotonic_ns'] = proof['monotonic_ns'] + 1
    elif fault == 'pending_write':
        proof['written_monotonic_ns'] = row['monotonic_ns'] + 1
    elif fault == 'reversed':
        proof['written_monotonic_ns'] = proof['monotonic_ns'] - 1
    request = decode_cdr(scenes._read(1057), ValidateRouteV2.Request)
    with pytest.raises(ValueError, match='CONTROLLER_VIEW_PROOF_ORDER'):
        scenes.view(row, request, execution.limits)


@pytest.mark.parametrize('include_raw', [True, False])
def test_source_change_between_proof_and_native_request(execution, include_raw):
    scenes = copy(execution.scenes)
    original = scenes.rows
    start = scenes._prior('observer_get_snapshot_request', 1208)
    scenes.rows = original[:1057]
    clock = original[1056][1]['written_monotonic_ns']
    for name, record in original[start:1209]:
        clock += 10
        scenes.rows.append((name, dict(record, monotonic_ns=clock, written_monotonic_ns=clock+1)))
    if include_raw:
        scenes.rows.append(('explore_refresh_scene.cdr', dict(monotonic_ns=clock+1, written_monotonic_ns=clock+2)))
    request = decode_cdr(execution.scenes._read(1057), ValidateRouteV2.Request)
    assert clock+3 < original[1057][1]['monotonic_ns']
    row = dict(original[1057][1], file=f'{len(scenes.rows):05d}_explore_native_request.gz')
    with pytest.raises(ValueError, match='CONTROLLER_VIEW_PROOF_ORDER'):
        scenes.view(row, request, execution.limits)


def test_refresh_cannot_finish_a_lease_started_before_the_refusal(execution, refreshed):
    scenes = copy(execution.scenes)
    prefix, _ = refreshed
    scenes.rows = list(prefix)
    start = scenes._prior('observer_get_snapshot_request', len(prefix))
    scenes.rows.insert(start+2, ('explore_motion_outcome.json', {}))
    source = scenes._view_snapshot(1049)[1]
    with pytest.raises(ValueError, match='CONTROLLER_VIEW_REFRESH_ORDER'):
        scenes._capture(len(scenes.rows), source, refresh=True)


@pytest.mark.parametrize('fault', ['extended', 'non_finite', 'negative_elapsed', 'missing_elapsed'])
def test_view_proof_cannot_outlive_the_guard_budget(execution, fault):
    scenes = copy(execution.scenes)
    read = scenes._read
    evidence = json.loads(read(1056))
    if fault == 'extended':
        evidence['proof']['expires'] += 60.
    elif fault == 'non_finite':
        evidence['proof']['expires'] = float('inf')
    elif fault == 'negative_elapsed':
        evidence['elapsed_s'] = -.001
    else:
        evidence.pop('elapsed_s')
    scenes._read = lambda i: json.dumps(evidence).encode() if i == 1056 else read(i)
    request = decode_cdr(read(1057), ValidateRouteV2.Request)
    with pytest.raises(ValueError, match='CONTROLLER_VIEW_ULD'):
        scenes.view(scenes.rows[1057][1], request, execution.limits)
