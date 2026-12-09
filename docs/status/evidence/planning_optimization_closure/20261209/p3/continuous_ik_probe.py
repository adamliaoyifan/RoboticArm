"""Finite read-only IK continuation; sampled endpoints are not passage certificates."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import subprocess
import time

ROOT = Path(__file__).resolve().parents[6]
INPUT = ROOT/'docs/status/evidence/planning_step1_diag/20261208/run4/edge1_upstream_join.json'
sys.path.insert(0, str(INPUT.parent.parent))
from archive_boundaries import raw_boundary


def steps(start, goal, spacing, maximum):
    distance = math.dist(start, goal)
    count = max(1, math.ceil(distance / spacing))
    return [tuple(a+(b-a)*i/count for a,b in zip(start,goal))
            for i in range(1,min(count,maximum)+1)], count


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def run(args):
    import rclpy
    from rclpy.serialization import deserialize_message, serialize_message
    from rosidl_runtime_py.convert import message_to_ordereddict
    from luggage_msgs.srv import RefineSnapshotToolTargetV2 as IK
    from luggage_msgs.srv import PlanSnapshotJointPathV2 as Connection
    rows=json.loads(INPUT.read_text())
    config=dict(spacing_m=.002,max_steps=args.max_steps,ik_budget_s=1.,segment_budget_s=1.,
                diagnostic_jump_rad=.25,input_sha256=sha(INPUT.read_bytes()),rows=len(rows),
                harness_sha256=sha(Path(__file__).read_bytes()),started_unix_s=time.time(),
                revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
                dirty_status=subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).splitlines())
    prepared=[]; indexes={}
    for row in rows:
        folder=ROOT/'docs/status/evidence/five_box_mixed_closed_loop/20261208'/row['run']/'runtime/prepare'
        if row['run'] not in indexes:
            indexes[row['run']]={r['file']:r for r in map(json.loads,(folder/'boundaries.jsonl').read_text().splitlines())}
        index=indexes[row['run']]
        ikraw=raw_boundary(folder,index[row['ik_context']['outside']['file']])
        connraw=raw_boundary(folder,index[row['file']])
        iq=deserialize_message(ikraw,IK.Request);cq=deserialize_message(connraw,Connection.Request)
        assert bytes(iq.scene_cdr)==bytes(cq.scene_cdr)
        assert iq.scene_sha256==row['scene_sha256'] and list(cq.goal_joints)==row['centre_joints']
        points,count=steps(row['ik_context']['plane']['target']['position_world'],
                           row['ik_context']['outside']['target']['position_world'],.002,args.max_steps)
        prepared.append((row,iq,cq,points,count,ikraw,connraw))
    args.output.mkdir(parents=True,exist_ok=False)
    config['cases']=[dict(instance_key=r['instance_key'],required_steps=n,ik_sha256=sha(ir),connection_sha256=sha(cr))
                     for r,_,_,_,n,ir,cr in prepared]
    (args.output/'frozen.json').write_text(json.dumps(config,indent=2)+'\n')
    if args.freeze_only:return
    assert all(n<=args.max_steps for _,_,_,_,n,_,_ in prepared), 'STEP_CAP_DOES_NOT_COVER_MATRIX'
    rclpy.init();node=rclpy.create_node('p3_continuous_ik_probe')
    ik=node.create_client(IK,'/joint_operation/refine_snapshot_tool_target')
    conn=node.create_client(Connection,'/joint_operation/plan_connection')
    assert ik.wait_for_service(timeout_sec=10) and conn.wait_for_service(timeout_sec=10)
    def call(client,request,directory,label):
        (directory/(label+'.request.cdr')).write_bytes(serialize_message(request))
        future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
        if not future.done():raise RuntimeError('RPC_TIMEOUT')
        response=future.result()
        (directory/(label+'.response.cdr')).write_bytes(serialize_message(response))
        return response
    try:
        controls=args.output/'controls';controls.mkdir()
        row,iq,cq,_,_,_,_=prepared[0]
        positive=copy.deepcopy(iq);positive.seed_joints=row['outside_joints'];positive.budget_s=1.
        a=call(ik,positive,controls,'known_valid_endpoint')
        negative=copy.deepcopy(positive);negative.scene_sha256='0'*64
        b=call(ik,negative,controls,'invalid_scene_identity')
        segment=copy.deepcopy(cq);segment.start_joints=row['centre_joints'];segment.goal_joints=row['centre_joints'];segment.budget_s=1.
        c=call(conn,segment,controls,'known_valid_centre')
        control_result=dict(positive=message_to_ordereddict(a),negative=message_to_ordereddict(b),segment=message_to_ordereddict(c))
        (controls/'results.json').write_text(json.dumps(control_result,indent=2)+'\n')
        assert a.success and not b.success and c.success, 'NATIVE_CONTROL_FAILURE'
        assert json.loads(c.diagnostics_json).get('direct_result')=='VALID'
        for ordinal,(row,iq,cq,points,count,ir,cr) in enumerate(prepared):
            directory=args.output/f'{ordinal:03d}';directory.mkdir()
            (directory/'original_ik.cdr').write_bytes(ir);(directory/'original_connection.cdr').write_bytes(cr)
            result=dict(instance_key=row['instance_key'],original_success=row['success'],required_steps=count,
                        endpoint_legal=False,passage_validated=False,steps=[],outcome='STEP_CAP_INCOMPLETE')
            previous=list(row['centre_joints']);all_segments=True
            try:
                for i,point in enumerate(points):
                    iq=copy.deepcopy(iq);iq.request_id=f'p3:{ordinal}:{i}:ik';iq.seed_joints=previous;iq.budget_s=1.
                    iq.world_from_tool.position.x,iq.world_from_tool.position.y,iq.world_from_tool.position.z=point
                    a=call(ik,iq,directory,f'{i:03d}.ik')
                    stage=dict(index=i,ik=message_to_ordereddict(a));result['steps'].append(stage)
                    if not a.success:
                        result['outcome']='IK_INCOMPLETE_OR_NO_VALID_PROPOSAL';break
                    current=list(a.joints);stage['raw_jump_rad']=max(abs(a-b) for a,b in zip(previous,current))
                    stage['large_jump_diagnostic']=bool(stage['raw_jump_rad']>.25)
                    cq=copy.deepcopy(cq);cq.request_id=f'p3:{ordinal}:{i}:segment';cq.start_joints=previous;cq.goal_joints=current;cq.budget_s=1.
                    checked=call(conn,cq,directory,f'{i:03d}.segment')
                    stage['segment']=message_to_ordereddict(checked)
                    direct=checked.success and json.loads(checked.diagnostics_json).get('direct_result')=='VALID'
                    all_segments=all_segments and direct
                    previous=current
                    if i+1==count:
                        result['endpoint_legal']=True;result['passage_validated']=all_segments
                        result['outcome']='PASSAGE_VALIDATED' if all_segments else 'ENDPOINT_ONLY'
                    if not direct:
                        result['first_segment_failure']=i
                        result['outcome']='SEGMENT_NOT_VALIDATED';break
            except Exception as error:result['outcome']='HARNESS_ERROR';result['error']=repr(error)
            finally:(directory/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('--max-steps',type=int,default=20);p.add_argument('--freeze-only',action='store_true')
    run(p.parse_args())
