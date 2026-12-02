"""Bounded RPC and transactional static sync controls, without a simulator."""
from concurrent.futures import Future
import json
from types import SimpleNamespace

import pytest
from moveit_msgs.msg import PlanningScene

from luggage_planning.motion.planning_scene_client import PlanningSceneClient
from test_static_workspace import sync_owner, guarded_scene  # shared behavioural fixtures


@pytest.mark.parametrize('discovery,reply,expected',[(.6,.3,True),(.6,.5,False),(1.,0.,False)])
def test_discovery_and_reply_share_one_budget(monkeypatch,discovery,reply,expected):
    from luggage_planning.motion import planning_scene_client as module
    now=[0.];calls=[];cleaned=[];logs=[]
    monkeypatch.setattr(module.time,'monotonic',lambda:now[0])
    future=Future()
    class Event:
        def set(self):pass
        def wait(self,timeout):
            calls.append(('reply_budget',timeout))
            now[0]+=min(reply,timeout)
            if reply<timeout:
                future.set_result(SimpleNamespace(success=True))
                return True
            return False
    monkeypatch.setattr(module.threading,'Event',Event)
    def ready(timeout_sec):
        now[0]+=min(discovery,timeout_sec)
        return True
    def send(request):
        calls.append(('send',request))
        return future
    client=PlanningSceneClient.__new__(PlanningSceneClient)
    client._node=SimpleNamespace(get_logger=lambda:SimpleNamespace(info=logs.append))
    endpoint=SimpleNamespace(wait_for_service=ready,call_async=send,
                             remove_pending_request=lambda value:cleaned.append(value))
    result,_=client._request(endpoint,object(),1.,'apply')
    assert (result is not None)==expected
    assert now[0]<=1.
    assert len([c for c in calls if c[0]=='send'])==(0 if discovery>=1 else 1)
    if not expected and discovery<1:
        assert cleaned==[future] and future.cancelled()
    assert json.loads(logs[-1].removeprefix('SCENE_RPC '))['elapsed_s']==now[0]


@pytest.mark.parametrize('budget',[0.,-1.,float('inf'),float('nan')])
def test_invalid_rpc_allowance_does_not_discover_or_send(budget):
    client=PlanningSceneClient.__new__(PlanningSceneClient)
    assert client._request(object(),object(),budget,'apply')[0] is None


def test_probe_miss_performs_no_mutation_then_same_owner_can_sync(sync_owner):
    f=sync_owner
    original=f.owner._scene.get_scene
    f.owner._scene.get_scene=lambda *args,**kwargs:None
    assert f.sync()==(False,'SYNC_STATIC_PROBE_NOT_READY') and f.calls==[]
    f.owner._scene.get_scene=original
    assert f.sync()[0] and len(f.calls)==1


@pytest.mark.parametrize('reply',[(False,'apply timeout'),(False,'apply rejected')])
def test_failed_mutation_stops_automatic_and_manual_resubmission(sync_owner,reply):
    f=sync_owner;writes=[]
    def apply(*args,**kwargs):
        writes.append(args[0])
        return reply
    f.owner._scene.apply_diff=apply
    assert f.sync()[1].startswith('SYNC_STATIC_WRITE_UNCONFIRMED:')
    assert f.owner._sync_stopped is True
    assert not f.sync()[0] and len(writes)==1


def test_verification_rejects_wrong_geometry_after_acknowledged_apply(sync_owner):
    f=sync_owner
    original=f.owner._scene.get_scene
    count=[0]
    def read(*args,**kwargs):
        count[0]+=1
        return original(*args,**kwargs) if count[0]==1 else PlanningScene()
    f.owner._scene.get_scene=read
    assert f.sync()[1].startswith('SYNC_STATIC_VERIFY_FAILED:')
    assert f.owner._sync_stopped is True


@pytest.mark.parametrize('phase',['apply','verify'])
def test_rpc_exception_after_write_disables_resubmission(sync_owner,phase):
    f=sync_owner;writes=[]
    original=f.owner._scene.get_scene
    def apply(*args,**kwargs):
        writes.append(args[0])
        if phase=='apply':
            raise RuntimeError('lost service reply')
        return True,'applied'
    def read(*args,**kwargs):
        if writes:
            raise RuntimeError('lost verification reply')
        return original(*args,**kwargs)
    f.owner._scene.apply_diff=apply
    f.owner._scene.get_scene=read
    assert not f.sync()[0] and f.owner._sync_stopped
    assert not f.sync()[0] and len(writes)==1


def test_merge_preserves_foreign_acm_and_verifies_pedestal_pairs(sync_owner):
    from luggage_planning.motion.planning_scene_client import set_acm_pair,acm_pair_allowed
    from luggage_planning.motion.moveit_state_validity import DECLARED_STRUCTURE_PAIRS
    f=sync_owner
    f.fixture.config['pedestal']=dict(enabled=True,size=[.6,.8,.4],translation=[.2,.3,.1],rotation_rpy=[0.,0.,0.])
    acm=PlanningScene().allowed_collision_matrix
    set_acm_pair(acm,'foreign_a','foreign_b',True)
    original_read=f.owner._scene.get_scene
    original_apply=f.owner._scene.apply_diff
    def read(*args,**kwargs):
        value=original_read(*args,**kwargs)
        value.allowed_collision_matrix=acm
        return value
    def apply(diff,timeout):
        nonlocal acm
        acm=diff.allowed_collision_matrix
        return original_apply(diff,timeout)
    f.owner._scene.get_scene=read
    f.owner._scene.apply_diff=apply
    assert f.sync()[0]
    assert acm_pair_allowed(acm,'foreign_a','foreign_b')
    assert all(acm_pair_allowed(acm,a,b) for a,b in DECLARED_STRUCTURE_PAIRS)


@pytest.mark.parametrize('response',[None,SimpleNamespace(success=False)])
def test_empty_or_negative_apply_response_is_not_success(response):
    client=PlanningSceneClient.__new__(PlanningSceneClient)
    client._client=object()
    client._request=lambda *args:(response,'apply empty response')
    ok,reason=client.apply_diff(PlanningScene())
    assert not ok and reason in ('apply empty response','apply rejected')
