from copy import copy, deepcopy
from functools import lru_cache
import json

import pytest
from rclpy.serialization import serialize_message

from chain_records import decode_cdr
from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.srv import CheckFrozenSuctionContactV2 as Contact, ValidateRouteV2
from test_saturation_elevation import box, rewrite
from test_saturation_scene import execution


def test_refusals_cannot_authorize_a_carry(monkeypatch, box):
    folder, check = box
    rewrite(monkeypatch, folder, '00606_actual_contact_response.gz', Contact.Response,
            lambda reply: setattr(reply, 'accepted', False))
    rewrite(monkeypatch, folder, '00607_settled_box_admission.json.gz', None,
            lambda record: record['verdict'].update(accepted=False, reason='insufficient_support'))
    assert check(False) == 446/560
    with pytest.raises(ValueError, match='CONTROLLER_CONTACT_RESPONSE'):
        check()


@pytest.fixture(scope='module')
def captures(execution):
    @lru_cache(maxsize=1)
    def request(row):
        return decode_cdr(execution.scenes._read(row), ValidateRouteV2.Request)

    return lru_cache(maxsize=1)(execution.scenes._load_capture), request


@pytest.fixture
def admission(execution, captures):
    scenes = copy(execution.scenes)
    scenes.rows = scenes.rows.copy()
    scenes._load_capture, request = captures
    replacements = {}
    scenes._read = lambda i: replacements[i] if i in replacements else execution.scenes._read(i)

    def validate(slot=607):
        end = slot + 16
        verdict = json.loads(scenes._read(end))
        geometry = execution.issued.predicted_attachment if verdict['index'] < 2 else execution.measured_geometry
        scenes.suffix(verdict, scenes.rows[end][1]['monotonic_ns'], request(slot+1), scenes.rows[slot+1][1],
                      geometry, False)

    return scenes, replacements, validate


@pytest.mark.parametrize('field,value', [
    ('budget_s', .75), ('budget_s', 0.), ('budget_s', 10.01),
    ('attachment_geometry_sha256', 'a'*64), ('measured_box_wdh', [1., 2., 3.]),
    ('box_from_contact_frame', [0.]*16), ('binding', None)])
def test_contact_query_uses_the_measured_attachment(admission, field, value):
    scenes, replacements, validate = admission
    query = decode_cdr(scenes._read(605), Contact.Request)
    if field == 'binding':
        query.binding.retention_id = 'foreign'
    else:
        setattr(query, field, value)
    replacements[605] = serialize_message(query)
    if field == 'budget_s' and value == .75:
        validate()
    else:
        with pytest.raises(ValueError, match='CONTROLLER_CONTACT_REQUEST'):
            validate()


@pytest.mark.parametrize('field,value', [
    ('checked', False), ('accepted', False), ('reason', 'refused'), ('evidence_sha256', 'a'*64),
    ('attachment_geometry_sha256', 'a'*64), ('quality_metrics_json', '{}'),
    ('world_from_contact_frame_at_observation', [0.]*16), ('binding', None)])
def test_carry_needs_the_sealed_observation_reply(admission, field, value):
    scenes, replacements, validate = admission
    reply = decode_cdr(scenes._read(606), Contact.Response)
    if field == 'binding':
        reply.binding.request_id = 'foreign'
    else:
        setattr(reply, field, value)
    replacements[606] = serialize_message(reply)
    with pytest.raises(ValueError, match='CONTROLLER_CONTACT_RESPONSE'):
        validate()


@pytest.mark.parametrize('field,reason', [('quality_metrics_json', 'QUALITY'), ('plane_height_offset_m', 'EVIDENCE')])
def test_matching_replies_still_need_the_actual_footprint(admission, field, reason):
    scenes, replacements, validate = admission
    reply = decode_cdr(scenes._read(606), Contact.Response)
    setattr(reply, field, '{}' if field == 'quality_metrics_json' else 1.)
    replacements[368] = replacements[606] = serialize_message(reply)
    with pytest.raises(ValueError, match='CONTROLLER_CONTACT_' + reason):
        validate()


@pytest.mark.parametrize('field', ['request_id', 'geometry_sha256', 'frozen_binding_sha256', 'actual_footprint_sha256'])
def test_carry_requires_the_stationary_proof(admission, field):
    scenes, replacements, validate = admission
    proof = json.loads(scenes._read(371))
    proof[field] = 'a'*64
    replacements[371] = json.dumps(proof).encode()
    error = 'EVIDENCE' if field == 'actual_footprint_sha256' else 'IDENTITY'
    with pytest.raises(ValueError, match='CONTROLLER_CONTACT_' + error):
        validate()


@pytest.mark.parametrize('a,b', [(605, 606), (604, 605), (606, 607), (606, 609), (603, 607)])
def test_only_one_ordered_contact_pair_can_admit_this_capture(admission, a, b):
    scenes, _, validate = admission
    scenes.rows[a] = scenes.rows[b]
    with pytest.raises(ValueError, match='CONTROLLER_ADMISSION_ORDER'):
        validate()


@pytest.mark.parametrize('slot', [99, 177, 273, 429, 509, 607, 705, 849, 927])
def test_every_native_admission_needs_its_own_positive_verdict(admission, slot):
    scenes, replacements, validate = admission
    record = json.loads(scenes._read(slot))
    record['verdict'].update(accepted=False, reason='refused')
    replacements[slot] = json.dumps(record).encode()
    with pytest.raises(ValueError, match='TOP_LEG4_PREDICTION' if slot == 705 else 'CONTROLLER_PLACEMENT_ADMISSION'):
        validate(slot)


@pytest.mark.parametrize('field,value', [
    ('accepted', 1), ('reason', 'refused'), ('support_ratio', 0.), ('geometry_digest', 'a'*64),
    ('elevation_evidence_digest', 'b'*64), ('predicted_settlement_interval_m', [0., .01])])
def test_accepted_placement_replays_the_measured_map(admission, field, value):
    scenes, replacements, validate = admission
    record = json.loads(scenes._read(607))
    record['verdict'][field] = value
    replacements[607] = json.dumps(record).encode()
    with pytest.raises(ValueError, match='CONTROLLER_PLACEMENT_ADMISSION'):
        validate()


def test_pick_admission_requires_the_detection_for_this_domain(admission):
    scenes, replacements, validate = admission
    goal = decode_cdr(scenes._read(0), ExecuteJointOperationV2.Goal)
    goal.detection.id = 'foreign'
    replacements[0] = serialize_message(goal)
    with pytest.raises(ValueError, match='observed domain and independent detection disagree'):
        validate(177)


def test_pick_admission_uses_the_prepared_support_policy(admission):
    scenes, _, validate = admission
    scenes.launch = deepcopy(scenes.launch)
    scenes.launch['vertical_policy']['vertical']['max_combined_release_drop_m'] += .01
    with pytest.raises(ValueError, match='PREPARED_SUPPORT_POLICY_MISMATCH'):
        validate(177)


@pytest.mark.parametrize('field', ['requested_slot', 'bound_released_target', 'compared_released_target'])
def test_retreat_binds_the_requested_slot_and_the_actual_release(admission, field):
    scenes, replacements, validate = admission
    record = json.loads(scenes._read(849))
    record['verdict'][field]['translation'][0] += .01
    replacements[849] = json.dumps(record).encode()
    with pytest.raises(ValueError, match='CONTROLLER_PLACEMENT_ADMISSION'):
        validate(849)
