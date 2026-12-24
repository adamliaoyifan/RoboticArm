"""Joined selection survives early map refusal; actual typed view/capture owner."""
from contextlib import contextmanager
import json
import time
from types import SimpleNamespace

import numpy as np
import pytest
from rclpy.serialization import serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict

from luggage_sim_runtime.operation_pickup import ObservedPickupPreparation
from luggage_sim_runtime.selected_suction_capture import SelectedSuctionCapture
from luggage_perception.ros_suction_domain import domain_to_message
from pickup_continuation_fixtures import case_archive
from test_adopted_suction_capture import adopted
from test_pickup_view_read_capture import read_port


@pytest.mark.parametrize('enabled', [False, True])
def test_joined_selection_is_saved_before_map_refusal(adopted, monkeypatch, enabled):
    f = adopted
    request, context, depth, labels = f.stage(374_881_000_000)
    domain = domain_to_message(context.domain)
    handler, read = read_port(f)
    events, records = [], []
    def call(client, message, name, **limits):
        events.append(name)
        assert limits['timeout'] > 0 and limits['deadline'] > time.monotonic()
        return read(message)
    @contextmanager
    def refused_map(**kwargs):
        events.append('map_refusal')
        raise ValueError('GRID_G_ACQUISITION_AGE_REFUSED')
        yield
    host = SimpleNamespace(call=call, record=lambda name,raw:records.append((name,raw)),
        create_client=lambda *args:events.append('create_client') or object(),
        detect=object(), domain=domain, images={}, folder=f.root,
        pickup_capture=SimpleNamespace(write=lambda *args,**kwargs:events.append('raw_capture') or {}),
        pickup_capture_count=0, pickup_capture_required=(), pickup_capture_active=True,
        map_session=SimpleNamespace(pin_identity=refused_map))
    if enabled: monkeypatch.setenv('ELFIN_SUCTION_INPUT_CAPTURE',str(f.root/'inputs'))
    else: monkeypatch.delenv('ELFIN_SUCTION_INPUT_CAPTURE',raising=False)
    monkeypatch.setattr('luggage_sim_runtime.operation_pickup.wait_observed_detection',
        lambda *args,**kwargs:(request.detection,domain))
    before = (message_to_ordereddict(request.detection),message_to_ordereddict(domain))
    (f.root/'selected_detection.cdr').write_bytes(serialize_message(request.detection))
    (f.root/'selected_domain.cdr').write_bytes(serialize_message(domain))
    helper = ObservedPickupPreparation(host)
    try:
        with pytest.raises(ValueError,match='GRID_G_ACQUISITION_AGE_REFUSED'):
            helper.plan(task_mode='floor')
        assert events == (['create_client','raw_capture','selected_suction_input','map_refusal']
                          if enabled else ['raw_capture','map_refusal'])
        assert before == (message_to_ordereddict(request.detection),message_to_ordereddict(domain))
        assert len(f.store._entries) == 0  # Read never creates frozen authorization.
        files = list((f.root/'inputs').glob('case-*'))
        assert len(files) == int(enabled)
        if enabled:
            saved = np.load(files[0]/'inputs.npz')
            np.testing.assert_array_equal(saved['depth_mm'],depth)
            np.testing.assert_array_equal(saved['plane_labels'],labels)
            helper.observe()
            assert len(list((f.root/'inputs').glob('case-*'))) == 1
            receipt = json.loads(next(raw for name,raw in records if name=='selected_suction_input_receipt.json'))
            assert receipt['read_success'] and receipt['stamp_ns'] == 374_881_000_000
    finally:
        (f.root/'selection_order.json').write_text(json.dumps(events,indent=2))


@pytest.mark.parametrize('fault', ['missing', 'wrong_generation', 'old_selection', 'transport', 'deadline', 'capture_io'])
def test_diagnostic_refusal_never_substitutes_inputs_or_changes_selection(adopted, fault):
    f = adopted
    request, context, _, _ = f.stage(10_000_000_000)
    domain = domain_to_message(context.domain)
    handler, read = read_port(f)
    if fault == 'missing': handler.context_lookup = lambda digest:None
    if fault == 'wrong_generation': domain.generation += 1
    if fault == 'old_selection': f.stage(11_000_000_000)
    if fault == 'capture_io':
        f.capture.pin = lambda *args:(_ for _ in ()).throw(OSError('declared diagnostic I/O failure'))
    records, calls = [], []
    def call(client, message, name, **limits):
        calls.append(message)
        if fault == 'transport': raise TimeoutError('declared transport failure')
        return read(message)
    capture = SelectedSuctionCapture(SimpleNamespace(create_client=lambda *args:object()),
        enabled=True,call=call,record=lambda name,raw:records.append(json.loads(raw)))
    before = (message_to_ordereddict(request.detection),message_to_ordereddict(domain))
    (f.root/'selected_detection.cdr').write_bytes(serialize_message(request.detection))
    (f.root/'selected_domain.cdr').write_bytes(serialize_message(domain))
    capture.capture(request.detection,domain,deadline=time.monotonic()+(-1. if fault=='deadline' else 10.))
    assert before == (message_to_ordereddict(request.detection),message_to_ordereddict(domain))
    assert len(calls) == int(fault!='deadline')
    assert not list((f.root/'inputs').glob('case-*'))
    assert len(f.store._entries) == 0
    assert records[-1]['read_success'] == (fault=='capture_io')
    # Successful service reply alone must never be reported as input persistence.
    assert 'capture_complete' not in records[-1]
    (f.root/'diagnostic_receipt.json').write_text(json.dumps(records,indent=2))
