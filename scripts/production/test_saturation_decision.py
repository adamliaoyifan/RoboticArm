"""Read-only terminal decision checks against the frozen 5feb1513 captures."""
import gzip
import io
import json
from pathlib import Path

import pytest
from rclpy.serialization import serialize_message
from uld_occ_observer.srv import GetSnapshot

import verify_live_decision as audit


ROOT = (Path(__file__).resolve().parents[2] / 'docs/status/evidence/sim-mainline'
        / 'closure_w2_10r.20261224_5feb1513')
pytestmark = pytest.mark.skipif(not ROOT.is_dir(), reason='5feb1513 captures not installed')


def terminal(round_id):
    world = ROOT/round_id/'world'
    driver = world/'operation/driver'
    report = json.loads((driver/'manifest.json').read_bytes())
    sent = driver/report['cycles'][-1]['prepare_records'][0]
    request = audit.deserialize_message(sent.read_bytes(), audit.PrepareJointOperationV2.Request)
    folder = world/'operation/prepare/cpp'/audit.sha256(request.request_id.encode())
    return world, report, folder


def replace_bytes(monkeypatch, path, raw):
    original = Path.read_bytes
    monkeypatch.setattr(Path, 'read_bytes', lambda p: raw if p == path else original(p))


def replace_rows(monkeypatch, path, rows):
    original = Path.open

    def changed(p, *args, **kwargs):
        if p == path:
            return io.StringIO('\n'.join(map(json.dumps, rows)))
        return original(p, *args, **kwargs)

    monkeypatch.setattr(Path, 'open', changed)


def change(monkeypatch, path, keys, value):
    data = json.loads(path.read_bytes())
    target = data
    for key in keys[:-1]:
        target = target[key]
    if value is None:
        del target[keys[-1]]
    else:
        target[keys[-1]] = value
    replace_bytes(monkeypatch, path, json.dumps(data).encode())


@pytest.mark.parametrize('round_id', ['R05', 'R06'])
def test_terminal_refusal_reconstructs_empty_and_nonempty_search(round_id):
    world, report, folder = terminal(round_id)
    assert bool(json.loads((folder/'result.json').read_bytes())['attempts']) == (round_id == 'R06')
    audit.verify_terminal_decision(world, report)


@pytest.mark.parametrize('file,keys,value,reason', [
    ('identity', ('operation', 'generation'), 1, 'PICKUP'),
    ('identity', ('operation', 'observation_stamp_ns'), 1, 'PICKUP'),
    ('identity', ('operation', 'contact_model_hash'), 'f'*64, 'PICKUP'),
    ('identity', ('operation', 'observation_id'), 'f'*64, 'INPUT'),
    ('identity', ('source', 'epoch'), '9', 'SOURCE'),
    ('identity', ('source', 'map_revision'), 1, 'SOURCE'),
    ('identity', ('source', 'last_integrated_stamp_ns'), 1, 'REFRESH_SOURCE_BACKWARDS'),
    ('identity', ('source', 'content_sha256'), 'f'*64, 'SOURCE'),
    ('identity', ('operation', 'snapshot_id'), 'f'*64, 'SCENE'),
    ('input', ('geometry', 'identity'), 'f'*64, 'SOURCE'),
    ('input', ('geometry', 'placed'), [], 'SOURCE'),
    ('input', ('geometry', 'blocked'), [], 'GEOMETRY'),
    ('input', ('observation_identity',), 'f'*64, 'INPUT'),
    ('input', ('boxes', 0, 'id'), 'other', 'ATTEMPT|PICKUP'),
    ('input', ('boxes', 0, 'dimensions_wdh', 2), .1, 'PICKUP'),
    ('input', ('boxes', 0, 'pickup_object_id'), 'other', 'PICKUP'),
    ('input', ('boxes', 0, 'world_from_pick_box', 'translation', 0), .1, 'PICKUP'),
    ('input', ('boxes', 0, 'bearing_direction', 'yaw_rad'), 1., 'PICKUP'),
    ('input', ('boxes', 0, 'contacts'), [], 'TRACE'),
    ('input', ('boxes', 0, 'contacts', 0, 'observation_id'), 'f'*64, 'CONTACTS'),
    ('input', ('boxes', 0, 'contacts', 0, 'offset_box_m', 2), .4, 'CONTACTS'),
    ('result', ('selected',), {}, 'SEARCH'),
    ('result', ('complete',), True, 'SEARCH'),
    ('result', ('execution_authority',), True, 'SEARCH'),
    ('result', ('status',), 'INPUT_INVALID', 'SEARCH'),
    ('result', ('elapsed_s',), 1200., 'SEARCH'),
    ('result', ('search', 'deadline_phase'), 'route', 'SEARCH'),
    ('result', ('search', 'timed_out'), True, 'SEARCH'),
    ('result', ('search', 'placements', 'selected', 'directed_poses'), 1, 'PLACEMENTS'),
    ('result', ('search', 'bindings', 0, 'visited'), 0, 'BINDINGS'),
    ('result', ('search', 'endpoints'), [], 'GUIDES'),
    ('result', ('attempts',), [], 'GUIDES'),
    ('result', ('attempts', 0, 'reason'), 'PLANNER_TIMEOUT', 'ATTEMPT'),
    ('result', ('attempts', 0, 'endpoint_probes', -1, 'reason'), 'ENDPOINT_DEADLINE', 'ATTEMPT'),
    ('result', ('search', 'endpoints', 0, 'terminal_failures'), {'TIMEOUT': 1}, 'GUIDES'),
])
def test_refusal_text_does_not_authorize_substitutions(monkeypatch, file, keys, value, reason):
    world, report, folder = terminal('R06')
    change(monkeypatch, folder/(file + '.json'), keys, value)
    with pytest.raises(ValueError, match=reason):
        audit.verify_terminal_decision(world, report)


@pytest.mark.parametrize('file,keys', [
    ('identity', ('operation', 'box_id')),
    ('input', ('boxes', 0, 'dimensions_wdh')),
    ('input', ('geometry', 'identity')),
    ('result', ('search',)),
    ('result', ('search', 'deadline_phase')),
    ('result', ('search', 'placements', 'selected')),
    ('result', ('attempts',)),
])
def test_withheld_fields_refuse(monkeypatch, file, keys):
    world, report, folder = terminal('R06')
    change(monkeypatch, folder/(file + '.json'), keys, None)
    with pytest.raises((ValueError, KeyError, TypeError)):
        audit.verify_terminal_decision(world, report)


def change_lease(monkeypatch, world, limit, age):
    path = world/'operation/prepare/boundaries.jsonl'
    rows = list(map(json.loads, path.read_text().splitlines()))
    for kind, schema, field, value in [('request', GetSnapshot.Request, 'max_age_ms', limit),
                                       ('response', GetSnapshot.Response, 'age_ns', age)]:
        row = next(r for r in reversed(rows) if r['boundary'] == 'observer_get_snapshot_' + kind)
        capture = path.parent/row['file']
        message = audit.deserialize_message(gzip.decompress(capture.read_bytes()), schema)
        setattr(message, field, value)
        raw = serialize_message(message)
        stored = gzip.compress(raw)
        row.update(bytes=len(raw), sha256=audit.sha256(raw),
                   stored_bytes=len(stored), stored_sha256=audit.sha256(stored))
        replace_bytes(monkeypatch, capture, stored)
    replace_rows(monkeypatch, path, rows)


@pytest.mark.parametrize('override,limit,age', [
    (None, 60000, 50_000_000),
    (None, 1000, 1_000_000_001),
    ('500', 1000, 50_000_000),
    (500, 500, 500_000_001),
    ('60000', 60000, 2_000_000_000),
])
def test_rehashed_observer_lease_cannot_set_its_own_freshness_limit(monkeypatch, override, limit, age):
    world, report, _ = terminal('R06')
    launch = world/'operation/launch.json'
    assert 'observer_max_age_ms' not in json.loads(launch.read_bytes())['resolved']
    if override is not None:
        change(monkeypatch, launch, ('resolved', 'observer_max_age_ms'), override)
    change_lease(monkeypatch, world, limit, age)
    with pytest.raises(ValueError, match='SATURATION_OBSERVER_AGE' if override is None else 'CONFIG_BINDING'):
        audit.verify_terminal_decision(world, report)


def test_rehashed_profile_cannot_inject_an_unrecognized_age_parameter(monkeypatch):
    from luggage_description.operation_defaults import operation_defaults
    from luggage_description.runtime_profile import canonical_hash

    world, report, _ = terminal('R06')
    path = world/'operation_profile.json'
    profile = json.loads(path.read_bytes())
    assert 'observer_max_age_ms' not in operation_defaults(str(world))
    profile['resolved']['observer_max_age_ms'] = '60000'
    profile['sources']['observer_max_age_ms'] = 'profile'
    digest = canonical_hash(profile)
    replace_bytes(monkeypatch, path, json.dumps(profile).encode())
    change(monkeypatch, world/'manifest.json', ('operation_config_sha256',), digest)
    path = world/'operation/launch.json'
    launch = dict(json.loads(path.read_bytes()), resolved=profile['resolved'], setting_sources=profile['sources'],
                  operation_config_sha256=digest, config_digest=digest)
    replace_bytes(monkeypatch, path, json.dumps(launch).encode())
    change_lease(monkeypatch, world, 60000, 2_000_000_000)
    with pytest.raises(ValueError, match='SATURATION_OBSERVER_AGE'):
        audit.verify_terminal_decision(world, report)


@pytest.mark.parametrize('file,keys,value', [
    ('operation/launch.json', ('resolved', 'observer_max_age_ms'), '60000'),
    ('operation/launch.json', ('resolved', 'operation_candidate_limit'), '1'),
    ('operation/launch.json', ('setting_sources', 'operation_candidate_limit'), 'forged-source'),
    ('operation/launch.json', ('config_digest',), '0'*64),
    ('operation/launch.json', ('operation_config_sha256',), '0'*64),
    ('operation_profile.json', ('resolved', 'observer_max_age_ms'), '60000'),
    ('operation_profile.json', ('sources', 'operation_candidate_limit'), 'forged-source'),
    ('manifest.json', ('operation_config_sha256',), '0'*64),
])
def test_saturation_binds_launch_settings_and_origins_to_frozen_profile(monkeypatch, file, keys, value):
    from accept_simulation import check_startup
    world, report, _ = terminal('R06')
    change(monkeypatch, world/file, keys, value)
    manifest = json.loads((world/'manifest.json').read_bytes())
    for saturation in (True, False):
        with pytest.raises(ValueError, match='CONFIG_BINDING|OPERATION_CONFIG_DIGEST_MISMATCH'):
            check_startup(world, dict(manifest, until_saturation=saturation), newton=True, ready=False)
    with pytest.raises(ValueError, match='CONFIG_BINDING|OPERATION_CONFIG_DIGEST_MISMATCH'):
        audit.verify_terminal_decision(world, report)


def test_terminal_truth_is_checked_against_step_not_just_recorded_ids(monkeypatch):
    world, report, _ = terminal('R06')
    path = world/'truth_pickup.jsonl'
    rows = list(map(json.loads, path.read_text().splitlines()))
    rows[-1]['pose'][0] += .04
    replace_rows(monkeypatch, path, rows)
    with pytest.raises(ValueError, match='TRUTH_SOURCE_MISMATCH'):
        audit.verify_terminal_decision(world, report)


@pytest.mark.parametrize('damage', ['position', 'stamp', 'velocity', 'repeated_axis', 'missing'])
def test_refused_start_requires_current_joint_feedback(monkeypatch, damage):
    from sensor_msgs.msg import JointState

    world, report, _ = terminal('R06')
    records = report['records']
    row = next(r for r in reversed(records) if r['file'].endswith('_prepare_joints.cdr'))
    path = world/'operation/driver'/row['file']
    msg = audit.deserialize_message(path.read_bytes(), JointState)
    if damage == 'missing':
        records.remove(row)
    elif damage == 'velocity':
        msg.velocity[0] = .01
    elif damage == 'position':
        msg.position[0] += .125
    elif damage == 'repeated_axis':
        msg.name[0] = msg.name[1]
    else:
        msg.header.stamp.sec -= 1
    raw = serialize_message(msg)
    row.update(bytes=len(raw), sha256=audit.sha256(raw))
    replace_bytes(monkeypatch, path, raw)
    with pytest.raises(ValueError, match='SATURATION_PREPARE_JOINTS'):
        audit.verify_terminal_decision(world, report)


def test_refused_start_requires_matching_physics_step(monkeypatch):
    from luggage_newton import step_trace

    world, report, _ = terminal('R05')
    sent = report['cycles'][-1]['prepare_records'][0]
    request = audit.deserialize_message((world/'operation/driver'/sent).read_bytes(),
                                        audit.PrepareJointOperationV2.Request)
    original = step_trace.iter_steps

    def displaced(path):
        for row in original(path):
            if row['arrival']['generation'] == request.generation:
                row['q'][0] += .125
            yield row

    monkeypatch.setattr(step_trace, 'iter_steps', displaced)
    with pytest.raises(ValueError, match='SATURATION_JOINT_STEP'):
        audit.verify_terminal_decision(world, report)


def test_saturated_audit_requires_terminal_cdr_before_trimming(monkeypatch):
    world, report, _ = terminal('R06')
    manifest = json.loads((world/'manifest.json').read_bytes())
    manifest.update(until_saturation=True, outcome='SATURATION_CAPTURED', loaded_boxes=len(report['completed_boxes']))
    replace_bytes(monkeypatch, world/'manifest.json', json.dumps(manifest).encode())
    sent = report['cycles'][-1]['prepare_records'][0]
    replace_bytes(monkeypatch, world/'operation/driver'/sent, b'corrupt')
    with pytest.raises(ValueError, match='CDR_DIGEST_' + sent):
        audit.audit(world)
