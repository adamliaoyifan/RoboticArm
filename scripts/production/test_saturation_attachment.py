"""Offline replay of measured attachment evidence in loaded plans and refusals."""
from collections import defaultdict, deque
import json
from pathlib import Path
import re

import pytest

from luggage_description._share import description_config_path
from luggage_description.operation_defaults import FrozenOperation
from luggage_description.payload_geometry.payload_envelope import LocalAxisMarginPolicy, PlanarPaddingPolicy
from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_msgs.msg import SuctionTopDomainV2
from luggage_newton.operation import resolved_configuration
from luggage_perception.ros_suction_domain import domain_from_message

import verify_live_decision as audit
from newton_clock import _payload


ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = ROOT/'docs/status/evidence'
DEFAULT = EVIDENCE/'sim-mainline/closure_w2_10r.20261224_5feb1513/R06/world'
HISTORY = EVIDENCE/'newton-migration/19-architecture'
LOCAL = HISTORY/'67c33a33/Cfour/world'
PROFILE = ROOT/'scripts/production/config/observed_cpp_vertical.yaml'
POLICY = ROOT/'src/luggage_planning/config/attachment_local_45_35_5.yaml'


def read(path):
    return json.loads(path.read_bytes())


def recorded_profile(world):
    if not world.is_dir():
        pytest.skip('recorded diagnostics not installed')
    launch = read(world/'operation/launch.json')
    profile = FrozenOperation.restore(read(world/'operation_profile.json'),
                                      read(world/'manifest.json')['operation_config_sha256'])
    assert profile.digest == launch['operation_config_sha256']
    assert profile == launch['resolved'] and profile.sources == launch['setting_sources']
    return profile


def replay_contacts(world, limits, *, refusal_only=False):
    driver = world/'operation/driver'
    prepare = world/'operation/prepare'
    report = read(driver/'manifest.json')
    records = {row['file']: row for row in report['records']}
    domains = [name for name in records if re.fullmatch(r'\d+_top_domain\.cdr', name)]
    groups = []
    with (prepare/'boundaries.jsonl').open() as stream:
        for row in map(json.loads, stream):
            if row['boundary'] == 'prepare_request':
                groups.append(defaultdict(deque))
            if groups:
                groups[-1][row['boundary']].append(row)

    def message(name, schema):
        return audit.load_cdr(driver/name, records[name], schema)

    model = load_suction_contact_model(description_config_path('suction_contact_model.yaml'))
    counts = []
    for cycle, name, group in zip(report['cycles'], domains, groups, strict=True):
        def capture(kind, schema):
            return audit.deserialize_message(_payload(prepare, group[kind].popleft()), schema)

        sent, received = cycle['prepare_records']
        request = message(sent, audit.PrepareJointOperationV2.Request)
        response = message(received, audit.PrepareJointOperationV2.Response)
        top = message(name, SuctionTopDomainV2)
        batches = len(group['quality_frozen_request'])
        if response.success:
            if refusal_only:
                continue
            audit._prefix_attachment(prepare, request, response, top, capture, batches, model, limits)
        else:
            assert group is groups[-1] and response.reason.endswith('NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES')
            assert capture('prepare_request', audit.PrepareJointOperationV2.Request) == request
            assert capture('domain_admission_input', SuctionTopDomainV2) == top
            folder = prepare/'cpp'/audit.sha256(request.request_id.encode())
            box, = read(folder/'input.json')['boxes']
            audit._terminal_contacts(request, domain_from_message(top), box, capture, batches, model, limits)
        assert not group['quality_frozen_request'] and not group['quality_frozen_response']
        counts.append(response.success)
    return counts


@pytest.mark.parametrize('world,loaded,policy', [
    (DEFAULT, 8, PlanarPaddingPolicy),
    (LOCAL, 3, LocalAxisMarginPolicy),
    (HISTORY/'8707dada/Ccapacity/world', 2, LocalAxisMarginPolicy),
])
def test_recorded_prefix_and_independent_refusal(world, loaded, policy):
    limits = audit._attachment_limits(world, recorded_profile(world))
    assert isinstance(limits, policy)
    assert replay_contacts(world, limits) == [True]*loaded + [False]


@pytest.mark.parametrize('refusal_only', [False, True])
@pytest.mark.parametrize('world,other,reason', [
    (LOCAL, DEFAULT, 'SATURATION_CONTACTS'),
    (DEFAULT, LOCAL, 'PAYLOAD_ENVELOPE_CONTACT_FACE_AMBIGUOUS'),
])
def test_cannot_swap_attachment_in_either_direction(world, other, reason, refusal_only):
    recorded_profile(world)
    wrong = audit._attachment_limits(other, recorded_profile(other))
    with pytest.raises(ValueError, match=reason):
        replay_contacts(world, wrong, refusal_only=refusal_only)


def test_refusal_requires_the_local_departure_margin(monkeypatch):
    limits = audit._attachment_limits(LOCAL, recorded_profile(LOCAL))
    original = Path.read_bytes

    def missing_margin(path):
        raw = original(path)
        if path.name != 'input.json':
            return raw
        data = json.loads(raw)
        del data['boxes'][0]['contacts'][-1]['lower_margin_m']
        return json.dumps(data).encode()

    monkeypatch.setattr(Path, 'read_bytes', missing_margin)
    with pytest.raises(ValueError, match='SATURATION_CONTACTS'):
        replay_contacts(LOCAL, limits, refusal_only=True)


def test_loaded_attachment_geometry_must_match_the_selected_contact(monkeypatch):
    limits = audit._attachment_limits(LOCAL, recorded_profile(LOCAL))
    original = audit.load_cdr

    def altered(path, record, schema):
        message = original(path, record, schema)
        if schema is audit.PrepareJointOperationV2.Response and message.success:
            message.plan.predicted_attachment.conservative_dimensions_wdh[0] += .01
        return message

    monkeypatch.setattr(audit, 'load_cdr', altered)
    with pytest.raises(ValueError, match='SATURATION_PREFIX_ATTACHMENT'):
        replay_contacts(LOCAL, limits)


@pytest.fixture
def frozen(tmp_path):
    producer = tmp_path/'producer'
    producer.mkdir()
    config = resolved_configuration(PROFILE, producer/'operation', attachment_config=POLICY)
    snapshot = Path(config['attachment_geometry_config'])
    moved = tmp_path/'moved'
    moved.mkdir()
    return moved, config, snapshot


def test_relocated_run_uses_only_its_own_copy(frozen):
    world, config, original = frozen
    with pytest.raises(ValueError, match='SATURATION_ATTACHMENT_SNAPSHOT'):
        audit._attachment_limits(world, config)
    local = world/original.name
    local.write_bytes(original.read_bytes())
    original.unlink()
    assert audit._attachment_limits(world, config) == LocalAxisMarginPolicy(.045, .035, .005, .005)
    local.write_bytes(local.read_bytes() + b'\n')
    with pytest.raises(ValueError, match='ATTACHMENT_CONFIG_DIGEST_MISMATCH'):
        audit._attachment_limits(world, config)


def test_symlink_to_external_snapshot_is_refused(frozen):
    world, config, original = frozen
    (world/original.name).symlink_to(original)
    with pytest.raises(ValueError, match='SATURATION_ATTACHMENT_SNAPSHOT'):
        audit._attachment_limits(world, config)


@pytest.mark.parametrize('fault', ['absent', 'null', 'empty', 'missing_source', 'wrong_source',
                                   'wrong_run', 'relative', 'unhashed', 'traversal'])
def test_frozen_setting_never_falls_back_to_default(frozen, fault):
    world, config, snapshot = frozen
    values, sources = dict(config), dict(config.sources)
    key = 'attachment_geometry_config'
    (world/snapshot.name).write_bytes(snapshot.read_bytes())
    if fault == 'absent':
        del values[key]
    elif fault == 'missing_source':
        del sources[key]
    elif fault == 'wrong_source':
        sources[key] = 'profile'
    else:
        values[key] = dict(null=None, empty='', wrong_run=str(world/snapshot.name),
                           relative=snapshot.name, unhashed=str(snapshot.parent/'attachment.yaml'),
                           traversal=str(snapshot.parent/'..'/snapshot.name))[fault]
    with pytest.raises(ValueError, match='SATURATION_ATTACHMENT_'):
        audit._attachment_limits(world, FrozenOperation(values, sources))


@pytest.mark.parametrize('raw', [b'planar_padding_m: 0.01\n',
                                 POLICY.read_bytes().replace(b'0.045', b'0.009'),
                                 POLICY.read_bytes().replace(b'0.035', b'0.009')])
def test_hash_alone_cannot_authorize_a_disallowed_policy(frozen, raw):
    world, config, snapshot = frozen
    name = 'attachment-' + audit.sha256(raw) + '.yaml'
    (world/name).write_bytes(raw)
    values = dict(config, attachment_geometry_config=str(snapshot.parent/name))
    with pytest.raises(ValueError, match='SATURATION_ATTACHMENT_POLICY'):
        audit._attachment_limits(world, FrozenOperation(values, config.sources))


@pytest.mark.parametrize('fault', ['loaded_envelope', 'selected_contact', 'terminal_envelope'])
def test_saturation_binds_the_same_policy_across_the_chain(monkeypatch, fault):
    recorded_profile(DEFAULT)
    driver = DEFAULT/'operation/driver'
    report = read(driver/'manifest.json')
    cycle = report['cycles'][-1 if fault == 'terminal_envelope' else 0]
    sent = driver/cycle['prepare_records'][0]
    request = audit.deserialize_message(sent.read_bytes(), audit.PrepareJointOperationV2.Request)
    folder = DEFAULT/'operation/prepare/cpp'/audit.sha256(request.request_id.encode())
    path = folder/('result.json' if fault == 'selected_contact' else 'input.json')
    data = read(path)
    if fault == 'selected_contact':
        selected = data['selected']
        selected['contact_sha256'] = next(c['observation_id'] for c in read(folder/'input.json')['boxes'][0]['contacts']
                                          if c['observation_id'] != selected['contact_sha256'])
        reason = 'SATURATION_PREFIX_ATTACHMENT'
    else:
        data['boxes'][0]['contacts'][0]['collision_dimensions_wdh'][1] += .01
        reason = 'SATURATION_CONTACTS'
    original = Path.read_bytes
    monkeypatch.setattr(Path, 'read_bytes', lambda p: json.dumps(data).encode() if p == path else original(p))
    with pytest.raises(ValueError, match=reason):
        audit.verify_terminal_decision(DEFAULT, report)
