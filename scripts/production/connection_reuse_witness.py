"""Verify selected old edges from original retained RPC/checker bytes.

Imports alone are not mechanism evidence. A witness needs an exact old edge,
current independent validation, native import provenance and changed endpoints.
This still authorizes no operation and proves no counterfactual speed benefit.
"""
import argparse
import hashlib
import json
from pathlib import Path

from connection_replay_inputs import boundary_bytes
from connection_backend_replay import payload


def edges(rows):
    """Exact raw joint vectors; winding and close-but-distinct paths survive."""
    return {tuple(sorted((tuple(a),tuple(b)))) for a,b in zip(rows,rows[1:])}


def analyze(inputs_path, runs):
    from luggage_msgs.srv import PlanSnapshotJointPathV2,PlanSnapshotJointPathV3,ValidateRouteV2
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message
    from luggage_planning.joint_operation.search_keys import input_key
    from luggage_planning.joint_operation.connection import validate_connection_response
    from luggage_planning.joint_operation.geometric_check import geometric_check_response

    raw=Path(inputs_path).read_bytes();inputs=json.loads(raw);input_hash=hashlib.sha256(raw).hexdigest()
    result=dict(schema='connection-reuse-witness-v1',capture_verdict='PASS',errors=[],sources=[],
        scope='Exact reused geometric edge under recorded scene and current independent checker; not execution authority or a speed claim.',
        configurations={},witnesses=[],cross_endpoint_reuse='not_evaluated')
    for path in runs:
        data=Path(path).read_bytes();report=json.loads(data);folder=Path(path).parent
        if (not report['capture_complete'] or report['errors'] or report['input_manifest_sha256']!=input_hash
                or report['session_mode']=='v2'):
            raise ValueError('COMPLETE_MATCHING_V3_REPLAY_REQUIRED')
        inventory={row['file']:row for row in report['payload_inventory']};ledger={}
        result['sources'].append(dict(file=str(path),sha256=hashlib.sha256(data).hexdigest()))
        def retained(relative, message_type):
            return deserialize_message(boundary_bytes(folder,dict(inventory[relative],encoding='gzip')),message_type)
        for row in report['attempts']:
            config=row['backend']+':'+report['session_mode']
            count=result['configurations'].setdefault(config,dict(attempts=0,import_calls=0,
                independently_valid=0,selected_old_edge_calls=0,cross_endpoint_witnesses=0))
            count['attempts']+=1
            source=inputs['selected'][row['frozen_index']]
            prefix=row['label']+f"/{row['index']:04d}"
            response=retained(prefix+'_response.cdr.gz',PlanSnapshotJointPathV3.Response)
            # Counters and provenance must come from the hashed original RPC,
            # including failed calls. A mutable summary cannot establish reuse.
            diag=json.loads(response.diagnostics_json or '{}')
            if not isinstance(diag,dict) or diag!=row.get('diagnostics',{}):
                raise ValueError('REUSE_RESPONSE_DIAGNOSTICS_MISMATCH')
            if ((response.session_id,response.generation)!=(row['session_id'],row['generation'])
                    or not response.control_success or response.success!=row.get('success')
                    or response.complete!=row.get('complete')
                    or (response.request_id,response.snapshot_id,response.model_sha256,response.scene_sha256)
                    !=(source['original_request_id'],source['snapshot_id'],source['model_sha256'],source['scene_sha256'])):
                raise ValueError('REUSE_RESPONSE_IDENTITY_MISMATCH')
            if diag.get('graph_imported_paths',0)>0:count['import_calls']+=1
            if not row.get('success'):continue
            query=deserialize_message(payload(Path(inputs_path).parent,source['request']),PlanSnapshotJointPathV2.Request)
            accepted=validate_connection_response(response,request_id=query.request_id,
                snapshot_id=query.snapshot_id,model_sha256=query.model_sha256,scene_sha256=query.scene_sha256,
                start=query.start_joints,goal=query.goal_joints)
            check=retained(prefix+'_check_request.cdr.gz',ValidateRouteV2.Request)
            verdict=retained(prefix+'_check_response.cdr.gz',ValidateRouteV2.Response)
            checked=geometric_check_response(verdict,check,query.model_sha256)
            original_scene=deserialize_message(bytes(query.scene_cdr),PlanningScene)
            rows=[tuple(point.positions) for point in response.geometric_path.points]
            if (not accepted.success or not checked.valid or not row.get('independent_check_valid')
                    or len(check.legs)!=1 or list(check.legs[0].sample_positions_flat)!=[q for point in rows for q in point]
                    or check.request_id!=query.request_id or check.scene_digest!=query.scene_sha256
                    or len(check.load_state_scenes)!=1
                    or input_key('reuse-checker-scene-v1',check.load_state_scenes[0])
                    !=input_key('reuse-checker-scene-v1',original_scene)):
                raise ValueError('CURRENT_REUSE_WITNESS_CHECK_REFUSED')
            count['independently_valid']+=1
            context=diag.get('graph_context_key','')
            if not context:continue  # cold mode deliberately retains no graph.
            key=(row['label'],row['session_id'],row['generation'],context)
            previous=ledger.setdefault(key,[])
            if diag['context_paths_before']!=len(previous):
                raise ValueError('CACHE_PATH_PROVENANCE_GAP')
            endpoints=(tuple(query.start_joints),tuple(query.goal_joints));current_edges=edges(rows)
            selected=(diag.get('graph_imported_paths',0)>0 and diag.get('solution_reused_edges',0)>0
                and (row['backend']!='thunder_recall' or diag.get('thunder_recall_selected')))
            if selected:
                count['selected_old_edge_calls']+=1
                for old in previous:
                    common=current_edges&old['edges']
                    if common and old['endpoints']!=endpoints:
                        count['cross_endpoint_witnesses']+=1
                        if len(result['witnesses'])<32:
                            result['witnesses'].append(dict(configuration=config,seed_index=row['seed_index'],
                                prior_response=old['response'],current_response=str(folder/(prefix+'_response.cdr.gz')),
                                independent_check=str(folder/(prefix+'_check_response.cdr.gz')),
                                graph_context_key=context,session_id=row['session_id'],generation=row['generation'],
                                prior_endpoints=old['endpoints'],current_endpoints=endpoints,
                                reused_edges=len(common),example_edge=min(common)))
                        break
            after=diag['context_paths_after']
            if after==len(previous)+1:
                previous.append(dict(edges=current_edges,endpoints=endpoints,
                    response=str(folder/(prefix+'_response.cdr.gz'))))
            elif after!=len(previous):raise ValueError('CACHE_PATH_PROVENANCE_INVALID_DELTA')
    if any(row['cross_endpoint_witnesses'] for row in result['configurations'].values()):
        result['cross_endpoint_reuse']='observed_in_recorded_scene'
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,required=True)
    parser.add_argument('--runs',nargs='+',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    try:result=analyze(args.inputs,args.runs)
    except Exception as error:
        result=dict(schema='connection-reuse-witness-v1',capture_verdict='FAIL',errors=[type(error).__name__+': '+str(error)],cross_endpoint_reuse='not_evaluated')
    with args.output.open('x') as stream:stream.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps({key:result[key] for key in ('capture_verdict','errors','cross_endpoint_reuse')}))
    return 0 if result['capture_verdict']=='PASS' else 1


if __name__=='__main__':raise SystemExit(main())
