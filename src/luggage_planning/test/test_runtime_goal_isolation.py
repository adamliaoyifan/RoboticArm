"""Synthetic call-chain controls: real execute/open/finalize, no native motion."""
import threading
from types import SimpleNamespace as NS
import pytest
from luggage_planning.joint_operation.runtime import JointOperationRuntime
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts

@pytest.mark.parametrize('old_released',[False,True])
@pytest.mark.parametrize('rpc_unresolved',[False,True])
def test_next_goal_refusal_resets_request_state_without_old_world_effects(tmp_path,old_released,rpc_unresolved):
    effects=[];journal=[]
    r=object.__new__(JointOperationRuntime)
    r._active=threading.Lock();r._uncertain=False;r.session=None
    r.directory=None;r.evidence_root=tmp_path;r.cleanup_budget=1.
    r.record=lambda *a:None
    r.checkpoint=lambda stage:journal.append(stage)
    r.journal=NS(used=lambda digest:False,write=journal.append)
    r.owner=NS(begin=lambda *a,**kw:object(),motion_lock=threading.Lock(),
        finish=lambda session:effects.append('owner_finish') or True)
    def result(**kw):return NS(success=False,reason='',**kw)
    r.action=NS(Result=result)
    p=object.__new__(OperationRuntimePorts)
    p.vertical_policy = None
    from luggage_planning.joint_operation.suffix_prefetch import SuffixPrefetch
    p.prefetch_job=SuffixPrefetch()
    p.native=NS(unresolved=lambda:False,next_request=None,witnesses=None)
    def refused(*a):raise ValueError('controlled prepared refusal')
    p.rpc=NS(call=refused,unresolved=lambda:rpc_unresolved)
    p.check_client=object();p.check_type=NS(Request=lambda **kw:NS(**kw))
    p.start_tolerance=.01;p.released=old_released;p.owned_payload=True;p.finalized=True
    p._pending_settlement = p._accepted_settlement = object()
    p.released_settlement_interval_m = (.024, .029)
    p.geometry='previous';p.finalize_world=lambda:effects.append('finalize_old_payload')
    r.ports=p
    handle=NS(request=NS(plan=NS(plan_digest='a'*64),budget_s=1.),is_cancel_requested=False,
        abort=lambda:effects.append('abort'))
    result=r.execute(handle)
    assert result.outcome=='STOPPED' and not result.may_have_payload
    assert result.reason=='ValueError:controlled prepared refusal'
    assert 'finalize_old_payload' not in effects
    assert (r.session is not None)==rpc_unresolved
    assert ('owner_finish' in effects)==(not rpc_unresolved)
    assert effects[-1]=='abort' and not r._active.locked()
    assert p.released is False and p.geometry is None
    assert p._pending_settlement is p._accepted_settlement is p.released_settlement_interval_m is None


def test_reset_cannot_discard_timed_out_native_request():
    from luggage_planning.joint_operation.suffix_prefetch import SuffixPrefetch
    p=object.__new__(OperationRuntimePorts)
    p.vertical_policy = None
    p.prefetch_job=SuffixPrefetch()
    p.native=NS(unresolved=lambda:True,next_request='old-request',witnesses=None)
    p.geometry='original-owner'
    with pytest.raises(ValueError,match='NATIVE_READONLY_WORK_UNRESOLVED'):
        p._reset_goal_state()
    assert p.geometry=='original-owner' and p.native.next_request=='old-request'


def test_response_recorded_then_deadline_expired_runs_late_cleanup(monkeypatch):
    from concurrent.futures import Future
    from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
    import luggage_planning.joint_operation.prepare_node as module
    clock=[0.];records=[];cleanup=[]
    future=Future();future.set_result(NS(handle='lease'))
    class Client:
        def service_is_ready(self):return True
        def call_async(self,request):return future
    client=Client()
    def record(kind,value):
        records.append(kind)
        if kind=='acquire_response':clock[0]=2.
    owner=NS(_inflight={},_rpc_completions={},_record=record,
        get_logger=lambda:NS(error=lambda text:pytest.fail(text)))
    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    with pytest.raises(TimeoutError):
        JointOperationPrepareNode._call(owner,client,'request',1.,'acquire',
            late_response=lambda result:cleanup.append(result.handle))
    assert records==['acquire_request','acquire_response','acquire_late_response']
    assert cleanup==['lease'] and owner._rpc_completions[client].is_set()


def test_unresolved_session_refuses_before_open_reset():
    from test_joint_operation_runtime import runtime_boundary
    r=runtime_boundary()
    effects=[]
    r.ports.released=False
    r.ports.open=lambda *a,**k:pytest.fail('unresolved ownership entered open')
    r.action=NS(Result=lambda **kw:NS(success=False,reason='',**kw))
    handle=NS(request=NS(plan=NS(plan_digest='b'*64)),is_cancel_requested=False,
        abort=lambda:effects.append('abort'))
    old=r.session
    result=r.execute(handle)
    assert r.session is old and effects==['abort']
    assert 'UNRESOLVED_OR_ALREADY_CONSUMED' in result.reason


def test_check_issued_associates_argument_before_rpc():
    p=object.__new__(OperationRuntimePorts)
    p.vertical_policy = None
    p.plan='issued';p.message='wire';p.check_client=object();p.deadline=1.
    p.check_type=NS(Request=lambda **kw:NS(**kw))
    sent=[]
    def call(client,request,*a):
        sent.append(request.plan)
        raise ValueError('reached owner')
    p.rpc=NS(call=call)
    assert p.check_issued('other') is False and sent==[]
    with pytest.raises(ValueError,match='reached owner'):p.check_issued('issued')
    assert sent==['wire']
