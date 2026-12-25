"""Reproduce a frozen measured footprint from a synthetic, flat cargo top."""
import json
from types import SimpleNamespace

import numpy as np
import pytest
from rclpy.serialization import serialize_message

from luggage_description._share import description_config_path
from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_msgs.action import ExecuteJointOperationV2 as Execute
from luggage_msgs.srv import CheckFrozenSuctionContactV2 as Check, RetainSuctionObservationV2 as Retain
from luggage_newton.entity import Arrival
from luggage_newton.truth_pickup import sample
from luggage_perception.frozen_suction_observation import FrozenSuctionObservations
from luggage_perception.frozen_suction_service import FrozenSuctionService, binding_to_message
from luggage_perception.ros_suction_domain import domain_to_message

from chain_vacuum import _SealModel, _check_seal_contact, _retained_bindings
from test_saturation_vacuum import DT, REVISION, pair, replace, write


@pytest.fixture
def seal(tmp_path):
    contact = load_suction_contact_model(description_config_path('suction_contact_model.yaml'))
    a, b, c, d = np.array([[-.275, -.2, .125], [.275, -.2, .125], [.275, .2, .125], [-.275, .2, .125]])
    surface = SimpleNamespace(points=np.array([a, b, c, a, c, d, -a, -b, -c]))
    model = _SealModel(surface, np.eye(4), contact, 8.)
    arrival = Arrival('carryon_42_1', 1)
    pickup = dict(phase='PICKUP', arrival=vars(arrival), sim_ns=DT, pose=[0.]*6 + [1.])
    box, context = sample(pickup, arrival, np.eye(4), model.grid, contact)
    goal = Execute.Goal(detection=box, top_domain=domain_to_message(context.domain))
    plan = goal.plan
    plan.request_id, plan.observation_id = 'contact', context.domain_sha256
    plan.scene_revision, plan.observation_stamp_ns = REVISION, DT
    plan.generation, plan.box_id = arrival.generation, arrival.model_name
    _, vacuum = pair(goal, True, 2*DT, SimpleNamespace(attach=lambda _: (True, 'seal confirmed')))
    store = FrozenSuctionObservations(max_records=1, max_bytes=64*1024*1024, lifetime_s=10.)
    binding = binding_to_message(store.retain(plan.request_id, plan.observation_id, context))
    service = FrozenSuctionService(store, context_provider=lambda: context, model_provider=lambda: contact)
    sent = Retain.Request(request_id=plan.request_id, observation_id=plan.observation_id, generation=1,
                          detection=box, domain_sha256=context.domain_sha256, expected_binding=binding)
    retained = service.retain(sent, Retain.Response())
    relative = np.diag([1., -1., -1., 1.])
    relative[2, 3] = .125
    request = Check.Request(binding=binding, budget_s=10., measured_box_wdh=list(context.domain.box_wdh),
                            box_from_contact_frame=relative.ravel().tolist(),
                            attachment_geometry_sha256=vacuum.conservative_geometry.geometry_digest)
    checked = service.check(request, Check.Response())
    assert retained.retained and checked.checked and checked.accepted, (retained.reason, checked.reason)
    evidence = SimpleNamespace(frozen_binding_sha256=binding.binding_sha256, actual_footprint_sha256=checked.evidence_sha256)
    prepare = tmp_path/'prepare'
    prepare.mkdir()
    row = dict(file='00001.cdr.gz', boundary='observation_retain_response')
    replace(prepare, row, serialize_message(retained))
    (prepare/'boundaries.jsonl').write_text(json.dumps(row)+'\n'+json.dumps(dict(boundary='prepare_response'))+'\n')
    messages = dict(retain_request=sent, retain_response=retained, actual_contact_request=request,
                    actual_contact_response=checked)

    def replay():
        rows = [dict(file='00000_stationary_vacuum_response_fields.json.gz', monotonic_ns=0)]
        for i, (name, msg) in enumerate(messages.items(), 1):
            record = dict(file=f'{i:05d}_{name}.gz', monotonic_ns=i)
            replace(tmp_path, record, serialize_message(msg))
            rows.append(record)
        rows.append(dict(file='00005_stationary_attachment_evidence.gz', monotonic_ns=5))
        write(tmp_path/'manifest.json', dict(records=rows))
        _check_seal_contact(tmp_path, goal, evidence, vacuum, pickup, model, _retained_bindings(prepare))

    return replay, evidence, messages


def test_seal_matches_measured_surface(seal):
    replay, _, _ = seal
    replay()


@pytest.mark.parametrize('name, error', [('frozen_binding_sha256', 'BINDING'), ('actual_footprint_sha256', 'FOOTPRINT')])
def test_substituted_digest(seal, name, error):
    replay, evidence, _ = seal
    setattr(evidence, name, '0'*64)
    with pytest.raises(ValueError, match='VACUUM_SEAL_'+error):
        replay()


@pytest.mark.parametrize('name, change, error', [
    ('retain_request', dict(generation=3), 'BINDING'),
    ('retain_response', dict(retained=False), 'BINDING'),
    ('actual_contact_request', dict(attachment_geometry_sha256='0'*64), 'GEOMETRY'),
    ('actual_contact_request', dict(budget_s=0.), 'GEOMETRY'),
    ('actual_contact_request', dict(measured_box_wdh=[1., 1., 1.]), 'GEOMETRY'),
    ('actual_contact_request', dict(box_from_contact_frame=np.eye(4).ravel().tolist()), 'GEOMETRY'),
    ('actual_contact_response', dict(accepted=False), 'FOOTPRINT'),
    ('actual_contact_response', dict(quality_metrics_json='{}'), 'FOOTPRINT'),
    ('actual_contact_response', dict(plane_height_offset_m=.001), 'FOOTPRINT'),
    ('actual_contact_response', dict(normal_difference_rad=.01), 'FOOTPRINT'),
    ('actual_contact_response', dict(evidence_sha256='0'*64), 'FOOTPRINT'),
    ('actual_contact_response', None, 'INVENTORY')])
def test_rehashed_contact_payload(seal, name, change, error):
    replay, _, messages = seal
    if change is None:
        del messages[name]
    else:
        for key, value in change.items():
            setattr(messages[name], key, value)
    with pytest.raises(ValueError, match='VACUUM_SEAL_'+error):
        replay()
