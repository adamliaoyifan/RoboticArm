"""ROI ranking remains bounded and cannot substitute prediction for motion."""
from types import SimpleNamespace as NS
import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
from luggage_planning.joint_operation import container_view_intent as policy


def fixture(monkeypatch, counts):
    calls=[]
    class Inputs:
        corners=np.array([[0,-1,-1],[0,1,-1],[0,1,1],[0,-1,1.]])
        axes=np.eye(3);targets=np.array([[0.,0.,0.],[0.,.1,0.]])
        record={'target_roi':True}
        def __init__(self,*args):args[-1]()
        def visibility(self,hint):return np.ones(counts[int(hint[0])],dtype=bool)
    def refine(*args):
        index=len(calls);calls.append(args)
        return (index,0,0,0,0,0),{'status':'refined'}
    monkeypatch.setattr(policy,'ObservationViewInputs',Inputs)
    monkeypatch.setattr(policy,'refine',refine)
    pose=PoseStamped();pose.pose.position.x=2.;pose.pose.orientation.w=1.
    return dict(launch={},context=NS(target_keys=((1,1,1),)),scene=object(),model=object(),intrinsics=object(),
        joint_names=tuple('j'+str(i) for i in range(6)),measured=NS(name=['j'+str(i) for i in range(6)],position=[0.]*6),
        baseline=pose,deadline=10.,clock=lambda:0.),calls


def test_selects_one_existing_eye_by_roi_count_then_travel(monkeypatch):
    args,calls=fixture(monkeypatch,[1,2,4,4]);records=[]
    _,hint,_,detail=policy.select_container_intent(**args,record=records.append)
    assert len(calls)==4 and hint[0]==2
    assert detail['selected']=='half_plus_center_aim' and detail['observation_is_admission'] is False
    assert len(records)==1


def test_no_predicted_gain_refuses_without_native_fallback(monkeypatch):
    args,calls=fixture(monkeypatch,[0,0,0,0]);records=[]
    with pytest.raises(RuntimeError,match='NO_PREDICTED_GAIN'):
        policy.select_container_intent(**args,record=records.append)
    assert len(calls)==4 and records[0]['status']=='no_predicted_roi_gain'


def test_expired_shared_deadline_stops_before_seed_search(monkeypatch):
    args,calls=fixture(monkeypatch,[1,2,3,4]);args['clock']=lambda:10.
    with pytest.raises(TimeoutError,match='INTENT_DEADLINE'):
        policy.select_container_intent(**args,record=lambda row:None)
    assert calls==[]
