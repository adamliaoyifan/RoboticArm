"""Real skip action adapter with controlled actuator ports; no physical return claim."""
from types import SimpleNamespace
import threading

import pytest
from luggage_msgs.action import RecoverOrSkipBoxV1
from luggage_msgs.srv import RemovePickupBoxV1
from moveit_msgs.msg import PlanningScene

from luggage_planning.joint_operation.skip_execution import SkipBoxExecution
from luggage_planning.joint_operation.safe_skip import SafeSkip,RecoveryReceipt
from luggage_planning.joint_operation.runtime import OperationJournal
from luggage_planning.motion.motion_ownership import MotionOwnership
from test_joint_operation_contracts import example_plan,seal_operation_plan


def fixture(tmp_path,monkeypatch,held=False):
    monkeypatch.setattr('luggage_planning.joint_operation.skip_execution.time.monotonic',lambda:1.)
    owner=MotionOwnership();failed_handle=object();failed=seal_operation_plan(example_plan()) if held else None
    records=[];removals=[]
    parent=SimpleNamespace(interlocked=lambda:False, owner=owner,_active=threading.Lock(),_uncertain=False,_restored_unresolved=False,
        pending_motion_command=None,handle=failed_handle,operation_deadline=10.,
        session=owner.begin('failed-operation',request_key=failed_handle) if held else None,
        machine=SimpleNamespace(plan=failed,may_have_payload=held),
        journal=OperationJournal(str(tmp_path/'state.json'),capacity=8),evidence_root=tmp_path,
        record=lambda name,value:records.append((name,value)),motion=SimpleNamespace(max_joint_age_ns=10**9))
    def feeder(client,request,deadline,name):
        removals.append((request,deadline))
        return RemovePickupBoxV1.Response(success=True,reason='confirmed',receipt_id='removal',
            arrival_id=request.arrival_id,removed_box_id=request.expected_box_id,pickup_clear_confirmed=True)
    parent.ports=SimpleNamespace(rpc=SimpleNamespace(call=feeder,unresolved=lambda:False),released=False,
        pickup_id='pickup_box',scene=lambda **kwargs:PlanningScene())
    adapter=SkipBoxExecution.__new__(SkipBoxExecution)
    adapter.parent=parent;adapter.node=SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=2)))
    adapter.action=RecoverOrSkipBoxV1;adapter.feeder_type=RemovePickupBoxV1;adapter.feeder='feeder'
    adapter.owns_session=False;adapter.handle=None;adapter.recovery=None
    adapter.fresh_vacuum=lambda **kwargs:(True,True) if parent.machine.may_have_payload else (False,False)
    adapter.wait_vacuum=lambda expected,**kwargs:None
    adapter.coordinator=SafeSkip(adapter,clock=lambda:1.)
    goal=RecoverOrSkipBoxV1.Goal(request_id='skip-1',arrival_id='arrival-1',pickup_task_id='task-1',
        failed_request_id=failed.identity.request_id if held else 'failed-prepare',
        failed_plan_digest=failed.plan_digest if held else '',feeder_box_id='physical-token',
        reason='CONTROLLED_FAILURE',may_have_payload=held,budget_s=120.)
    state=[]
    handle=SimpleNamespace(request=goal,is_cancel_requested=False,publish_feedback=lambda value:None,
        succeed=lambda:state.append('success'),abort=lambda:state.append('abort'))
    return adapter,parent,handle,records,removals,state


def test_pre_pick_skip_actual_adapter_has_one_feeder_mutation_and_durable_replay(tmp_path,monkeypatch):
    adapter,parent,handle,records,removals,state=fixture(tmp_path,monkeypatch)
    result=adapter.execute(handle)
    assert result.success and result.disposition=='SKIPPED',result.reason
    assert parent.session is None and parent.owner.snapshot()['active'] is None
    assert parent.journal.value['active'] is None
    repeated=adapter.execute(handle)
    assert repeated==result and len(removals)==1
    assert parent.journal.skip_receipt('skip-1')['result']['success']


def test_held_action_keeps_owner_sequence_and_original_execution_deadline(tmp_path,monkeypatch):
    adapter,parent,handle,_,removals,_=fixture(tmp_path,monkeypatch,True)
    original=parent.session
    def recover(request,safety):
        assert parent.session is original and request.deadline==10.
        assert parent.session.request_key is handle
        parent.machine.may_have_payload=False
        return RecoveryReceipt(True,'recovered',request.failed_plan_digest,safety.owner_token,True,True,True,'controlled')
    adapter.recover=recover
    result=adapter.execute(handle)
    assert result.success,result.reason
    assert len(removals)==1 and removals[0][1]==10.
    assert parent.journal.used(handle.request.failed_plan_digest)
    assert any(event['kind']=='explicit_recovery_continuation' for event in parent.owner.snapshot()['events'])


def test_failed_return_retains_journal_and_owner_without_feeder_action(tmp_path,monkeypatch):
    adapter,parent,handle,_,removals,_=fixture(tmp_path,monkeypatch,True)
    original=parent.session
    def refuse(*args):raise ValueError('CURRENT_RETURN_COLLISION')
    adapter.recover=refuse
    result=adapter.execute(handle)
    assert not result.success and not removals
    assert parent.session is original and parent.machine.may_have_payload
    assert parent.journal.value['active']['plan_digest']==handle.request.failed_plan_digest
    assert parent.owner.begin('next box') is None
    assert adapter.execute(handle)==result and not removals


def test_released_but_unconfirmed_loading_cannot_be_removed_as_skipped(tmp_path,monkeypatch):
    adapter,parent,handle,_,removals,_=fixture(tmp_path,monkeypatch,True)
    parent.ports.released=True;parent.machine.may_have_payload=False
    # The ordinary runtime may discharge a safely empty failed action, while
    # preserving its last released operation for this explicit reconciliation.
    parent.owner.finish(parent.session);parent.session=None
    handle.request.may_have_payload=False
    result=adapter.execute(handle)
    assert not result.success and result.physical_placed and not removals


def test_unresolved_skip_shutdown_keeps_durable_owner_without_terminal_feedback(tmp_path,monkeypatch):
    from luggage_planning.joint_operation.runtime import JointOperationRuntime
    adapter,parent,handle,_,removals,_=fixture(tmp_path,monkeypatch,True)
    adapter.recover=lambda *args:(_ for _ in ()).throw(ValueError('CURRENT_RETURN_COLLISION'))
    assert not adapter.execute(handle).success
    parent.skip_box=adapter;parent.motion.cancel=lambda:None
    handle.publish_feedback=lambda value:pytest.fail('feedback after action terminal')
    JointOperationRuntime.shutdown(parent)
    assert parent.session is not None and not removals
    assert parent.journal.value['active']['stage']=='SHUTDOWN_SKIP_UNRESOLVED'
