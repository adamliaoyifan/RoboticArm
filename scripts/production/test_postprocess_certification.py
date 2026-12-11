import copy
from types import SimpleNamespace as NS

import pytest

from postprocess_certification import OfflineTrajectoryCertifier


def certifier(monkeypatch, *, done=True, reason=''):
    import rclpy.serialization as serialization
    from luggage_planning.joint_operation import certification
    import postprocess_certification as module
    request = NS(legs=[], request_id='', budget_s=0.)
    response = NS(detail='native response')
    future = NS(done=lambda: done, result=lambda: response)
    calls, removed, records = [], [], []
    monkeypatch.setattr(serialization, 'deserialize_message', lambda data, kind: copy.deepcopy(request))
    monkeypatch.setattr(serialization, 'serialize_message', lambda message: repr(message).encode())
    monkeypatch.setattr(certification, '_valid_response', lambda *args: reason)
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.)
    client = NS(call_async=lambda req: calls.append(req) or future,
                remove_pending_request=lambda f: removed.append(f))
    executor = NS(spin_until_future_complete=lambda *args, **kwargs: None)
    gate = OfflineTrajectoryCertifier(b'original', NS(), (), {'model_sha256': 'model'},
        False, 'case', lambda name, data, rows: rows.append((name, data)), client, executor)
    return gate, calls, removed, records


def test_native_success_records_bound_request_and_response(monkeypatch):
    gate, calls, removed, records = certifier(monkeypatch)
    certificate = gate.certify(None, 20., records, 'control')
    assert len(certificate) == 64 and not gate.native_busy and removed == []
    assert calls[0].request_id == 'postprocess_matrix_case_control'
    assert calls[0].budget_s == 10.
    assert [row[0] for row in records[:2]] == ['control_request', 'control_response']
    assert records[-1]['reason'] == 'NATIVE_VALID'


def test_timeout_keeps_uncertain_native_state(monkeypatch):
    gate, calls, removed, records = certifier(monkeypatch, done=False)
    with pytest.raises(TimeoutError, match='NO_OVERLAPPING_DISPATCH'):
        gate.certify(None, 20., records, 'timeout')
    assert gate.native_busy and len(removed) == 1 and len(calls) == 1
    assert len(records) == 1


def test_expired_budget_does_not_dispatch(monkeypatch):
    gate, calls, removed, records = certifier(monkeypatch)
    assert gate.certify(None, 10., records, 'expired') is None
    assert calls == [] and records == [] and not gate.native_busy


def test_native_refusal_does_not_issue_certificate(monkeypatch):
    gate, calls, removed, records = certifier(monkeypatch, reason='COLLISION')
    assert gate.certify(None, 20., records, 'refused') is None
    assert records[-1]['reason'] == 'COLLISION' and not gate.native_busy


@pytest.mark.parametrize('positions,accepted', [([0., 1., 2.], True), ([0., 2.], False)])
def test_replacement_preserves_required_interior_anchor(monkeypatch, positions, accepted):
    import rclpy.serialization as serialization
    from luggage_planning.joint_operation import certification
    gate, calls, removed, records = certifier(monkeypatch)
    def trajectory(values):
        return NS(joint_names=['joint'], points=[NS(positions=[q], velocities=[0.],
            accelerations=[0.], time_from_start=NS(sec=index, nanosec=0))
            for index, q in enumerate(values)])
    gate.original = trajectory([0., 1., 2.])
    gate.anchors = (1,)
    gate.identity['leg_index'] = 0
    original_request = NS(legs=[NS(edge_id='carry')])
    monkeypatch.setattr(serialization, 'deserialize_message', lambda data, kind:
        copy.deepcopy(original_request) if data == b'original' else trajectory(positions))
    legs = []
    def wire(leg):
        legs.append(leg)
        return NS(knots=[], n_samples=3, sample_times_ns=[0, 1, 2], sample_positions_flat=positions)
    monkeypatch.setattr(certification, '_wire_leg', wire)
    if accepted:
        assert gate.certify(b'replacement', 20., records, 'changed')
        assert len(legs) == 1 and len(calls[0].route_digest) == 64
        assert calls[0].legs[0].sample_positions_flat == positions
    else:
        with pytest.raises(ValueError, match='REQUIRED_ANCHOR_CHANGED'):
            gate.certify(b'replacement', 20., records, 'changed')
        assert calls == [] and legs == []
