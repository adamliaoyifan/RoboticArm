"""Freeze four carry inputs and three real empty-view inputs, never fill gaps."""
import argparse,gzip,hashlib,json
from pathlib import Path


def main():
    from rclpy.serialization import deserialize_message as decode,serialize_message as encode
    from luggage_msgs.srv import PrepareJointOperationV2,ValidateRouteV2,PlanSnapshotJointPathV2
    from moveit_msgs.msg import PlanningScene,Constraints
    from trajectory_msgs.msg import JointTrajectory
    from luggage_planning.joint_operation.certification import _valid_response
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();out=args.output.resolve();out.mkdir(exist_ok=False)
    old=args.root/'docs/status/evidence/placement_motion_batches/20261130/g4'
    work=args.root/'docs/status/evidence/placement_efficiency/20261201'
    cases=[('carry0',old/'offline_matrix01/prep01_batched_eit_case0_ordered',work/'stage2/native_probe06'),
           ('carry1',old/'offline_matrix01/prep04_batched_eit_case1_ordered',work/'adapters01/carry1'),
           ('carry2',old/'offline_matrix01/prep07_batched_eit_case2_ordered',work/'adapters01/carry2'),
           ('carry3',old/'offline_matrix01/prep02_batched_rrt_case0_ordered',work/'adapters01/carry3')]
    report=dict(scope='frozen_four_carry_three_view_inputs',independent_carry_workloads=3,cases=[],errors=[])
    def save(name,model,semantic,request_raw,response_raw,scene,seed,anchors,constraints,model_hash,leg_index,origin):
        target=out/name;target.mkdir()
        request=decode(request_raw,ValidateRouteV2.Request)
        response=decode(response_raw,ValidateRouteV2.Response)
        reason=_valid_response(response,request,model_hash)
        if reason:raise ValueError('ORIGINAL_CERTIFICATE:'+reason)
        files={'model.urdf':model,'model.srdf':semantic,'scene.cdr':encode(scene),'seed.cdr':encode(seed),
               'original_request.cdr':request_raw,'original_response.cdr':response_raw}
        files.update({f'span_{i}.cdr':encode(c) for i,c in enumerate(constraints)})
        for filename,data in files.items():(target/filename).write_bytes(data)
        vmax=min(request.joint_velocity_limits);amax=min(request.joint_acceleration_limits)
        (target/'config.txt').write_text(' '.join(map(str,[10.,0,.01,vmax,amax,len(anchors),*anchors])))
        item=dict(name=name,model_sha256=model_hash,leg_index=leg_index,anchors=anchors,origin=origin,
            hashes={k:hashlib.sha256(v).hexdigest() for k,v in files.items()})
        (target/'identity.json').write_text(json.dumps(item,indent=2));report['cases'].append(item)
    for name,case,exported in cases:
      try:
        preparation=decode(gzip.decompress((case/'prepare_response.cdr.gz').read_bytes()),PrepareJointOperationV2.Response)
        plan=preparation.plan;seed=decode((exported/'seed.cdr').read_bytes(),JointTrajectory)
        rows=[tuple(p.positions) for p in seed.points]
        alternatives=[]
        for trace in json.loads(preparation.trace_json):
            if not isinstance(trace,list) or not trace or trace[0]!='aperture_selected':continue
            anchor_rows=[tuple(t['joints']) for t in trace[2]]
            if all(q in rows for q in anchor_rows):
                indices=[rows.index(q) for q in anchor_rows]
                if indices==sorted(set(indices)) and 0<indices[0] and indices[-1]<len(rows)-1:
                    alternatives.append(indices)
        if len(alternatives)!=1:raise ValueError('UNIQUE_ORDERED_APERTURE_PROVENANCE_REQUIRED')
        anchors=alternatives[0];constraints=[]
        for first,last in zip([0,*anchors],[*anchors,len(rows)-1]):
            group=[decode((exported/f'span_{i}.cdr').read_bytes(),Constraints) for i in range(first,last)]
            if not group or any(c!=group[0] for c in group):raise ValueError('CONSTRAINT_CHANGED_INSIDE_ANCHORS')
            constraints.append(group[0])
        boundaries=[json.loads(line) for line in (case/'prepare/boundaries.jsonl').read_text().splitlines()]
        def boundary(kind):
            row=next(r for r in reversed(boundaries) if r['boundary']==kind)
            raw=gzip.decompress((case/'prepare'/row['file']).read_bytes())
            if hashlib.sha256(raw).hexdigest()!=row['sha256']:raise ValueError('BOUNDARY_HASH')
            return raw
        req,res=boundary('certification_request'),boundary('certification_response')
        if hashlib.sha256(req+res).hexdigest()!=plan.certificate_id:raise ValueError('PLAN_CERTIFICATE_MISMATCH')
        request=decode(req,ValidateRouteV2.Request);index=next(i for i,l in enumerate(request.legs) if l.edge_id=='carry')
        scene=decode((exported/'scene.cdr').read_bytes(),PlanningScene)
        if scene!=request.load_state_scenes[request.legs[index].load_state_index]:raise ValueError('FROZEN_SCENE_MISMATCH')
        save(name,(exported/'model.urdf').read_bytes(),(exported/'model.srdf').read_bytes(),req,res,scene,seed,
             anchors,constraints,plan.model_sha256,index,str(case))
      except Exception as error:report['errors'].append(dict(case=name,reason=type(error).__name__+':'+str(error)))
    runtime=old/'live_runs/single01/runtime';execution=runtime/'execution/6649184361684640_897efb7a11524de0'
    records=json.loads((execution/'manifest.json').read_text())['records']
    def raw_record(record):
        raw=gzip.decompress((execution/record['file']).read_bytes())
        if hashlib.sha256(raw).hexdigest()!=record['sha256']:raise ValueError('EXECUTION_HASH_MISMATCH')
        return raw
    queries=[r for r in records if r['file'].endswith('_explore_native_request.gz')]
    for number,record in enumerate(queries):
      name=f'view{number}'
      try:
        req=raw_record(record);request=decode(req,ValidateRouteV2.Request)
        index=records.index(record);response_record=records[index+1]
        if not response_record['file'].endswith('_explore_native_response.gz'):raise ValueError('VIEW_RESPONSE_MISSING')
        res=raw_record(response_record)
        if len(request.legs)!=1:raise ValueError('SINGLE_VIEW_REQUIRED')
        leg=request.legs[0];scene=request.load_state_scenes[leg.load_state_index]
        if leg.carrying or scene.robot_state.attached_collision_objects:raise ValueError('EMPTY_VIEW_REQUIRED')
        matches=[]
        for r in records[:index]:
            if not r['file'].endswith('_explore_connection_request.gz'):continue
            q=decode(raw_record(r),PlanSnapshotJointPathV2.Request)
            if (list(q.start_joints)==list(leg.knots.points[0].positions)
                and list(q.goal_joints)==list(leg.knots.points[-1].positions)
                and decode(bytes(q.scene_cdr),PlanningScene)==scene):matches.append(q)
        if len(matches)!=1:raise ValueError('UNIQUE_VIEW_CONSTRAINT_PROVENANCE_REQUIRED')
        model=(runtime/'robot.urdf').read_bytes();semantic=(runtime/'robot.srdf').read_bytes()
        save(name,model,semantic,req,res,scene,leg.knots,[],[matches[0].path_constraints],
             hashlib.sha256(model+semantic).hexdigest(),0,str(execution/record['file']))
      except Exception as error:report['errors'].append(dict(case=name,reason=type(error).__name__+':'+str(error)))
    report['complete']=len(report['cases'])==7 and not report['errors']
    (out/'manifest.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(dict(complete=report['complete'],cases=[r['name'] for r in report['cases']],errors=report['errors'])))
    return 0 if report['complete'] else 1


if __name__=='__main__':raise SystemExit(main())
