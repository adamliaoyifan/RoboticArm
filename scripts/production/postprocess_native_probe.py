"""Diagnostic native postprocessor replay; never a scored performance gate.

Retains every original carry knot as an anchor because this probe does not yet
extract the router's required_positions evidence. This conservative restriction
must not be presented as the planned four-arm acceptance matrix.
"""
import argparse
import gzip
import hashlib
import json
import subprocess
import time
from pathlib import Path


def main():
    import yaml
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_msgs.srv import PrepareJointOperationV2, ValidateRouteV2
    from moveit_msgs.msg import Constraints, PlanningScene
    from trajectory_msgs.msg import JointTrajectory
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',type=Path,required=True)
    parser.add_argument('--worker',type=Path,required=True)
    parser.add_argument('--evidence',type=Path,required=True)
    args=parser.parse_args();args.evidence.mkdir(parents=True,exist_ok=False)
    result=dict(scope='diagnostic_all_original_knots_anchored',certified=False,
        performance_gate='not_evaluated',case=str(args.case.resolve()),capture_complete=False)
    started=time.monotonic()
    try:
        params=yaml.safe_load((args.case/'parameters.yaml').read_text())['validate_route_v2']['ros__parameters']
        plan=deserialize_message(gzip.decompress((args.case/'prepare_response.cdr.gz').read_bytes()),
            PrepareJointOperationV2.Response).plan
        boundaries=[json.loads(line) for line in (args.case/'prepare/boundaries.jsonl').read_text().splitlines()]
        row=next(row for row in reversed(boundaries) if row['boundary']=='certification_request')
        raw=gzip.decompress((args.case/'prepare'/row['file']).read_bytes())
        assert hashlib.sha256(raw).hexdigest()==row['sha256']
        request=deserialize_message(raw,ValidateRouteV2.Request)
        # Join against the exact plan, not simply the newest unqualified scene.
        response_row=next(row for row in reversed(boundaries) if row['boundary']=='certification_response')
        response_raw=gzip.decompress((args.case/'prepare'/response_row['file']).read_bytes())
        assert hashlib.sha256(response_raw).hexdigest()==response_row['sha256']
        response=deserialize_message(response_raw,ValidateRouteV2.Response)
        assert response.all_valid and response.route_digest==request.route_digest
        assert hashlib.sha256(raw+response_raw).hexdigest()==plan.certificate_id
        carry=plan.legs[3].trajectory.trajectory
        assert plan.legs[3].name=='carry'
        scene=request.load_state_scenes[request.legs[3].load_state_index]
        # Recover constraints only from successful connections whose exact
        # simplified path occurs in the final selected carry. No empty defaults.
        from luggage_msgs.srv import PlanSnapshotJointPathV2
        from luggage_planning.joint_operation.polyline_timing import polyline_vertices
        requests={}; edge_constraints=[[] for _ in range(len(carry.points)-1)]
        rows=tuple(tuple(p.positions) for p in carry.points)
        for record in boundaries:
            if record['boundary'] not in ('connection_request','connection_response'):continue
            data=gzip.decompress((args.case/'prepare'/record['file']).read_bytes())
            assert hashlib.sha256(data).hexdigest()==record['sha256']
            if record['boundary']=='connection_request':
                query=deserialize_message(data,PlanSnapshotJointPathV2.Request)
                requests[query.request_id]=query
                continue
            answer=deserialize_message(data,PlanSnapshotJointPathV2.Response)
            if not answer.success or not answer.complete:continue
            query=requests[answer.request_id]
            if query.model_sha256!=plan.model_sha256:continue
            query_scene=deserialize_message(bytes(query.scene_cdr),PlanningScene)
            if any(getattr(query_scene,key)!=getattr(scene,key)
                   for key in scene.get_fields_and_field_types() if key!='world'):continue
            # Original search can use a proposal-only scene then validate its
            # repaired path against full occupancy. Import ONLY the named path
            # constraints and exact path provenance; use the certified complete
            # scene below, never inherit the proposal's collision verdict.
            path=tuple(tuple(p.positions) for p in answer.geometric_path.points)
            if len(path)<2:continue
            for start in range(len(rows)-1):
                if rows[start] not in path:continue
                for stop in range(start+1,len(rows)):
                    if rows[stop] not in path:continue
                    matching=False
                    for first in (i for i,q in enumerate(path) if q==rows[start]):
                        for last in (i for i,q in enumerate(path) if q==rows[stop] and i>first):
                            if polyline_vertices(rows[start:stop+1])==polyline_vertices(path[first:last+1]):
                                matching=True;break
                        if matching:break
                    if not matching:continue
                    for index in range(start,stop):edge_constraints[index].append(query.path_constraints)
        for options in edge_constraints:
            if not options:raise ValueError('CONNECTION_SPAN_PROVENANCE_MISSING')
            if any(option!=options[0] for option in options):raise ValueError('AMBIGUOUS_SPAN_CONSTRAINTS')
        files={'model.urdf':params['robot_description'].encode(),
            'model.srdf':params['robot_description_semantic'].encode(),
            'scene.cdr':serialize_message(scene),'seed.cdr':serialize_message(carry)}
        files.update({'span_%d.cdr'%i:serialize_message(options[0]) for i,options in enumerate(edge_constraints)})
        for name,data in files.items():(args.evidence/name).write_bytes(data)
        vmax=min(request.joint_velocity_limits);amax=min(request.joint_acceleration_limits)
        anchors=list(range(1,len(carry.points)-1))
        (args.evidence/'config.txt').write_text(' '.join(map(str,[10.,0,.01,vmax,amax,len(anchors),*anchors])))
        result['inputs']={name:hashlib.sha256(data).hexdigest() for name,data in files.items()}
        result['original_duration_s']=carry.points[-1].time_from_start.sec+carry.points[-1].time_from_start.nanosec/1e9
        began=time.monotonic()
        with (args.evidence/'worker.stdout').open('wb') as out,(args.evidence/'worker.stderr').open('wb') as err:
            process=subprocess.run([str(args.worker.resolve()),str(args.evidence.resolve()),str((args.evidence/'output.cdr').resolve())],stdout=out,stderr=err,timeout=11.)
        result.update(exit_code=process.returncode,worker_wall_s=time.monotonic()-began)
        if process.returncode:raise RuntimeError((args.evidence/'worker.stderr').read_text()[-4096:])
        output=deserialize_message((args.evidence/'output.cdr').read_bytes(),JointTrajectory)
        assert output.points[0].positions==carry.points[0].positions
        assert output.points[-1].positions==carry.points[-1].positions
        for point in carry.points:assert any(p.positions==point.positions for p in output.points)
        result.update(candidate_knots=len(output.points),candidate_duration_s=output.points[-1].time_from_start.sec+output.points[-1].time_from_start.nanosec/1e9,
            reason='CANDIDATE_ONLY_REQUIRES_CONTROLLER_CERTIFICATION')
    except Exception as error:
        result['error']=type(error).__name__+':'+str(error)
    finally:
        result.update(capture_complete=True,elapsed_s=time.monotonic()-started)
        (args.evidence/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
    return int('error' in result)


if __name__=='__main__':raise SystemExit(main())
