"""Enumerate offered carry seeds without any native service or success claim."""
import json,math
from collections import Counter
from scipy.spatial.transform import Rotation
from luggage_planning.joint_operation.aperture import ApertureRouter
from luggage_planning.joint_operation.ik import SnapshotIKResult
from carry_replay_inputs import BASE,load_inputs,qualify

def main():
    data=load_inputs();qualify(data);queries=[];offered=[]
    class QueryLog:
        def query(self,*args):
            value=data.reader.query(*args)
            queries.append(dict(query_xyz=list(args[:3]),yaw=args[3],reason=value.reason,cell=list(value.cell),available_branches=len(value.branches)))
            return value
    class IKLog:
        def refine(self,scene,target,seed,*,request_id,**kwargs):
            offered.append(dict(request_id=request_id,seed=list(seed)))
            return SnapshotIKResult(True,False,'ENUMERATION_ONLY_NOT_A_NATIVE_RESULT')
    for unit in data.units:
        router=ApertureRouter(data.aperture,data.model,IKLog(),None,max_points=6,max_seeds=3,hull=data.hull,atlas=QueryLog())
        router.connect(unit.candidate,unit.start,unit.goal,request_id=unit.branch,deadline=float('inf'),cancelled=lambda:False,trace=[])
    output=dict(passed=True,scope='Exact production router seed enumeration with qualified atlas; failure stub only completes enumeration and is not IK evidence.',
        query_count=len(queries),query_reasons=dict(Counter(q['reason'] for q in queries)),offered_ik_seeds=len(offered),
        added_atlas_seeds=sum(':atlas:' in row['request_id'] for row in offered),native_calls=0,queries=queries,offered=offered)
    with (BASE/'carry_seed_inventory01.json').open('x') as stream:json.dump(output,stream,indent=2)
    print(json.dumps({k:v for k,v in output.items() if k not in ('queries','offered')}))
if __name__=='__main__':main()
