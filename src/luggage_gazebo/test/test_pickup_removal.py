"""Physics feeder receipt/idempotence controls without simulator geometry leakage."""
import threading
from types import SimpleNamespace
from geometry_msgs.msg import Pose
from luggage_msgs.srv import RemovePickupBoxV1
from luggage_gazebo.pickup_removal import PickupRemoval


def fixture(tmp_path):
    calls=[]
    node=SimpleNamespace(_carry_transition_lock=threading.Lock(),_rigid_attachment=None,
        _current_model='box-1',_current_box=SimpleNamespace(pose=Pose()),_current_ref=None,_measured=None,
        _pose_mismatch=lambda actual,expected:None,_publish_box_state=lambda:calls.append('publish'),
        _delete_model=lambda model,timeout:calls.append(('delete',model)))
    owner=PickupRemoval.__new__(PickupRemoval);owner.node=node;owner.directory=tmp_path;owner.capacity=8
    owner.service=RemovePickupBoxV1
    def snapshot(folder,name,deadline):
        (folder/(name+'.txt')).write_text(name)
        return {'box-1':Pose(),'robot':Pose()} if name=='before' else {'robot':Pose()}
    owner.snapshot=snapshot
    request=RemovePickupBoxV1.Request(request_id='remove-1',arrival_id='arrival-1',expected_box_id='box-1',
        owner_token='owner-1',budget_s=10.)
    return owner,node,request,calls


def test_confirmed_removal_is_replayed_without_deleting_a_new_box(tmp_path):
    owner,node,request,calls=fixture(tmp_path)
    result=owner.handle(request,RemovePickupBoxV1.Response())
    assert result.success and result.pickup_clear_confirmed
    node._current_model='box-2'
    replay=owner.handle(request,RemovePickupBoxV1.Response())
    assert replay==result
    assert calls==[('delete','box-1'),'publish'] and node._current_model=='box-2'


def test_unconfirmed_physical_delete_never_reissues_mutation(tmp_path):
    owner,node,request,calls=fixture(tmp_path)
    def snapshot(folder,name,deadline):
        (folder/(name+'.txt')).write_text(name)
        return {'box-1':Pose(),'robot':Pose()}
    owner.snapshot=snapshot
    result=owner.handle(request,RemovePickupBoxV1.Response())
    assert not result.success and 'STILL_OBSERVED' in result.reason
    assert owner.handle(request,RemovePickupBoxV1.Response())==result
    assert calls==[('delete','box-1')] and node._current_model=='box-1'


def test_body_outside_original_pickup_support_refuses_without_deletion(tmp_path):
    owner,node,request,calls=fixture(tmp_path)
    node._pose_mismatch=lambda actual,expected:'outside pickup'
    result=owner.handle(request,RemovePickupBoxV1.Response())
    assert not result.success and not calls
