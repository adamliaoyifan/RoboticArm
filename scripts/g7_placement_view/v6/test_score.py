from copy import deepcopy
import pytest
from score_view import STAGES, check


@pytest.mark.parametrize('fault',['wrong-id','empty-leg','projection','late','failed-with-path'])
def test_wrong_display_cannot_pass(fault):
    path=[dict(name=name,points=[[0,1,2],[1,2,3]]) for name in STAGES]
    summary=dict(placement_id='a',elapsed_ns=10**9,validation=dict(recheck_ns=10**9),
                 path=deepcopy(path),diagnostic='STUDY_CANDIDATE_VERIFIED')
    screen=dict(item='a',seconds=3,state='VERIFIED')
    check(screen,summary,'a',path)
    if fault=='wrong-id':
        screen['item']='b'
    elif fault=='empty-leg':
        path[0]['points']=[]
        summary['path']=path
    elif fault=='projection':
        path[1]['points'][0][0]+=1
    elif fault=='late':
        screen['seconds']=70
    else:
        screen['state']='FAILED'
    with pytest.raises(AssertionError):
        check(screen,summary,'a',path)
