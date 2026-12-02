"""Deterministic request ownership and asynchronous cleanup controls."""
from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from luggage_msgs.srv import PlanSnapshotJointPathV2, PlanSnapshotJointPathV3
from luggage_planning.joint_operation.connection_session import NativeSessionConnectionPort


@pytest.fixture
def port(monkeypatch):
    clock = [1000]
    monkeypatch.setattr('luggage_planning.joint_operation.connection_session.time.monotonic_ns', lambda:clock[0])
    value = NativeSessionConnectionPort.__new__(NativeSessionConnectionPort)
    value.transport_service = PlanSnapshotJointPathV3
    value.backend, value.random_seed, value.direct_check = 'lazy_prm', 7, False
    value.reuse_graph, value.max_session_bytes = True, 64*1024**2
    value.owner = value.cleanup = value.cleanup_identity = None
    value.control_calls = 0
    events, requests, errors = [], [], []
    value.recorder = lambda *args:events.append(args)
    value.logger = SimpleNamespace(error=errors.append)
    def call(request):
        future = Future()
        requests.append((request,future))
        return future
    value.client = SimpleNamespace(call_async=call)
    return SimpleNamespace(value=value,clock=clock,events=events,requests=requests,errors=errors)


def closed(request, **overrides):
    values = dict(session_id=request.session_id,generation=request.generation,
                  control_success=True,session_reason='SESSION_CLOSED')
    values.update(overrides)
    return PlanSnapshotJointPathV3.Response(**values)


def test_requests_keep_owner_absolute_deadline_and_original_query_identity(port):
    value=port.value
    with pytest.raises(ValueError,match='EXPLICIT_CONNECTION_SESSION_REQUIRED'):
        value.transport_request(PlanSnapshotJointPathV2.Request())
    value.begin('prepare-1',50.)
    query=PlanSnapshotJointPathV2.Request(request_id='original-rpc',snapshot_id='frozen-map',budget_s=5.)
    wire=value.transport_request(query,guide_positions=((0.,)*6,))
    assert (wire.session_id,wire.generation,wire.deadline_monotonic_ns)==('prepare-1',1000,50_000_000_000)
    assert (wire.request_id,wire.snapshot_id,wire.budget_s)==('original-rpc','frozen-map',5.)
    assert wire.sampling_mode=='aperture_mixture' and list(wire.guide_positions_flat)==[0.]*6
    port.clock[0]+=500
    again=value.transport_request(query)
    assert again.deadline_monotonic_ns==wire.deadline_monotonic_ns
    assert again.generation==wire.generation and again.sampling_mode=='global'
    with pytest.raises(ValueError,match='ALREADY_ACTIVE'):
        value.begin('another-owner',100.)


def test_pending_cleanup_blocks_next_owner_until_exact_terminal_ack(port):
    value=port.value
    value.begin('prepare-1',50.);value.finish();value.finish()
    assert value.owner is None and value.control_calls==1 and len(port.requests)==1
    request,future=port.requests[0]
    assert request.operation=='CLOSE'
    with pytest.raises(ValueError,match='CLEANUP_PENDING'):
        value.begin('prepare-2',100.)
    future.set_result(closed(request))
    port.clock[0]+=1
    value.begin('prepare-2',100.)
    assert value.owner==('prepare-2',1001,100_000_000_000)
    assert not port.errors
    assert [event[0] for event in port.events]==['close_request','close_response']


@pytest.mark.parametrize('overrides',[
    dict(session_id='foreign'),dict(generation=999),dict(control_success=False),
    dict(session_reason='SESSION_ACTIVE')])
def test_wrong_cleanup_ack_cannot_release_native_ownership(port,overrides):
    value=port.value;value.begin('prepare-1',50.);value.finish()
    request,future=port.requests[0];future.set_result(closed(request,**overrides))
    with pytest.raises(ValueError,match='CLEANUP_UNCONFIRMED'):
        value.begin('prepare-2',100.)
    assert port.errors==['CONNECTION_SESSION_CLEANUP_UNCONFIRMED']


def test_failed_cleanup_submission_preserves_owner_for_explicit_retry(port):
    value=port.value;value.begin('prepare-1',50.)
    def failed(request):
        raise RuntimeError('transport down')
    original=value.client.call_async;value.client.call_async=failed
    with pytest.raises(RuntimeError,match='transport down'):
        value.finish()
    assert value.owner is not None
    value.client.call_async=original;value.finish()
    request,future=port.requests[0];future.set_result(closed(request))
    assert value.cleanup.done() and value.owner is None


def test_control_reply_identity_and_refusal_are_not_path_authority(port):
    value=port.value;value.begin('prepare-1',50.)
    request=value.transport_request(PlanSnapshotJointPathV2.Request())
    response=PlanSnapshotJointPathV3.Response(session_id=request.session_id,generation=request.generation,
        control_success=True,success=True)
    assert value.control_error(response,request)==''
    response.generation+=1
    assert value.control_error(response,request)=='CONNECTION_SESSION_RESPONSE_IDENTITY_MISMATCH'
    response.generation=request.generation;response.control_success=False;response.session_reason='SESSION_DEADLINE'
    assert value.control_error(response,request)=='CONNECTION_SESSION_REFUSED:SESSION_DEADLINE'
