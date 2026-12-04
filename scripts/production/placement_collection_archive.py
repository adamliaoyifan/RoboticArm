"""Recover connector/certificate evidence from original boundary bytes.

Read-only with respect to the source run. A dependency means the work was in
the certificate cursor's retained dependency set; it does not prove that every
edge was used by the final curve. Original RPC identities are never renamed.
"""
import argparse
from collections import Counter, defaultdict
import gzip
import json
from pathlib import Path

from connection_replay_inputs import boundary_bytes, digest, query_identity
from connection_model_resources import model_resources


REJECTIONS = ('bounds_rejections', 'constraint_rejections',
              'self_collision_rejections', 'environment_collision_rejections',
              'unclassified_collision_rejections')


def trace_links(trace):
    queued, results, dispatched = {}, {}, {}
    consumers = defaultdict(list)
    for row in trace:
        if row[0] == 'work_enqueued':
            queued[row[1]] = row
        elif row[0] == 'work_result':
            results[row[1]] = row
        elif row[0] == 'work_dispatched':
            consumers[row[2]].append(row[1])
            if row[3] > 0:
                if row[2] in dispatched:raise ValueError('MULTIPLE_RESULT_PRODUCERS')
                dispatched[row[2]] = row[1]
    by_rpc, descendants = {}, defaultdict(list)
    for result_id, row in results.items():
        if not row[8]:
            continue
        work = queued.get(dispatched.get(result_id))
        by_rpc[row[8]] = dict(result_id=result_id, state=row[3], reason=row[4],
            work_id=work[1] if work else None, candidate_id=work[4] if work else None,
            dependencies=work[5] if work else [],
            witness_key=work[7] if work else None, attempt_key=work[8] if work else None,
            consumer_work_ids=consumers[result_id])
        if row[2] == 'certification' and work:
            for dependency in work[5]:
                if dependency in results and results[dependency][8]:
                    descendants[results[dependency][8]].append(row[8])
    return by_rpc, descendants


def classify(success, reason, descendants, certificates):
    outcomes = [certificates[r]['all_valid'] for r in descendants if r in certificates]
    if success and False in outcomes:
        return 'successful_dependency_of_failed_certificate'
    if not success and any(s in reason for s in ('DEADLINE', 'TIMEOUT', 'STATE_CHECK_CAP')):
        return 'search_timeout_or_cap'
    if success and True in outcomes:
        return 'successful_dependency_of_valid_certificate'
    if not success:
        return 'other_failure'
    return 'successful_without_downstream_certificate'


def select_edges(rows):
    """Two per declared class/box, no backfill, exact consumed-input dedup."""
    classes = ('successful_dependency_of_failed_certificate', 'search_timeout_or_cap',
               'successful_dependency_of_valid_certificate', 'other_failure')
    selected, bins = {}, []
    for box in sorted({r['box'] for r in rows}):
        for category in classes:
            pool = sorted((r for r in rows if r['box'] == box and r['selection_class'] == category),
                          key=lambda r: (-r['rpc_wall_s'], r['request_sha256']))
            unique = {}
            for row in pool:
                unique.setdefault(row['input_identity'], row)
            chosen = list(unique.values())[:2]
            bins.append(dict(box=box, category=category, available=len(unique), selected=len(chosen)))
            for row in chosen:
                original = selected.setdefault(row['input_identity'], dict(row, consumers=[]))
                original['consumers'].append(dict(box=box, category=category, rpc_id=row['rpc_id']))
    return sorted(selected.values(), key=lambda r: r['request_sha256']), bins


def recover(run, output):
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_msgs.srv import PlanSnapshotJointPathV2 as Connection, ValidateRouteV2 as Cert, PrepareJointOperationV2
    from moveit_msgs.msg import PlanningScene
    output.mkdir(parents=True, exist_ok=False)
    root = run/'runtime/prepare'
    raw_journal = (root/'boundaries.jsonl').read_bytes()
    journal = [json.loads(l) for l in raw_journal.splitlines()]
    traces = {}
    for path in (run/'driver').glob('prepare_trace*.json'):
        trace = json.loads(path.read_text())
        links, descendants = trace_links(trace)
        owners = {rpc.split(':')[0] for rpc in links}
        if len(owners) != 1:
            raise ValueError('TRACE_OWNER_AMBIGUOUS:'+str(path))
        traces[next(iter(owners))] = (links, descendants, trace, str(path), digest(path.read_bytes()))
    owners, pending, calls, certificates, errors = {}, {}, [], {}, []
    owner = None
    for row in journal:
        kind = row['boundary']
        if kind == 'prepare_request':
            request = deserialize_message(boundary_bytes(root,row), PrepareJointOperationV2.Request)
            owner = request.request_id
            owners[owner] = len(owners)+1
        if kind not in ('connection_request','connection_response','certification_request','certification_response'):
            continue
        service = Connection if kind.startswith('connection_') else Cert
        obj = deserialize_message(boundary_bytes(root,row), service.Request if kind.endswith('_request') else service.Response)
        if kind.endswith('_request'):
            key = (service.__name__,obj.request_id)
            if key in pending:
                raise ValueError('DUPLICATE_PENDING_RPC')
            pending[key] = (row,obj,owner)
            continue
        request_row, request, request_owner = pending.pop((service.__name__, obj.request_id))
        links, descendants, trace, _, _ = traces[request_owner]
        link = links.get(obj.request_id,{})
        common = dict(box=owners[request_owner],owner_request_id=request_owner,rpc_id=obj.request_id,
            request_file=request_row['file'],request_sha256=request_row['sha256'],
            response_file=row['file'],response_sha256=row['sha256'],
            request_monotonic_ns=request_row['monotonic_ns'],response_monotonic_ns=row['monotonic_ns'],
            rpc_wall_s=(row['monotonic_ns']-request_row['monotonic_ns'])/1e9, **link)
        if service is Cert:
            if (obj.route_digest,obj.scene_digest)!=(request.route_digest,request.scene_digest):
                raise ValueError('CERTIFICATE_IDENTITY_MISMATCH')
            legs = [dict(edge_id=l.edge_id, knots=len(l.knots.points),
                duration_s=(l.knots.points[-1].time_from_start.sec+l.knots.points[-1].time_from_start.nanosec/1e9)
                    if l.knots.points else None,
                curve_sha256=digest(serialize_message(l.knots))) for l in request.legs]
            certificates[obj.request_id] = dict(common,all_valid=obj.all_valid,result=obj.result,detail=obj.detail,
                route_digest=obj.route_digest,scene_digest=obj.scene_digest,model_sha256=obj.model_sha256,
                service_s=obj.service_time_ns/1e9,legs=legs,
                leg_results=[dict(edge_id=l.edge_id,valid=l.valid,reason=l.reason,detail=l.detail,
                    first_invalid_sample=l.first_invalid_sample,n_samples=l.n_samples) for l in obj.leg_results])
        else:
            if (obj.snapshot_id,obj.model_sha256,obj.scene_sha256)!=(request.snapshot_id,request.model_sha256,request.scene_sha256):
                raise ValueError('CONNECTOR_IDENTITY_MISMATCH')
            if digest(bytes(request.scene_cdr)) != request.scene_sha256:
                raise ValueError('SCENE_HASH_MISMATCH')
            diag = json.loads(obj.diagnostics_json)
            missing = [f for f in (*REJECTIONS,'accepted_states','initialization_s','endpoint_check_s',
                'pipeline_s','output_check_s','first_geometry_s','rejection_order') if f not in diag]
            if not missing and sum(diag[f] for f in (*REJECTIONS,'accepted_states')) != obj.checked_states:
                errors.append(dict(rpc_id=obj.request_id,reason='STATE_COUNT_NOT_CONSERVED'))
            calls.append(dict(common,success=obj.success,complete=obj.complete,reason=obj.reason,
                checked_states=obj.checked_states,backend_elapsed_s=obj.elapsed_s,diagnostics=diag,
                unknown_rpc_overhead_s=common['rpc_wall_s']-obj.elapsed_s,diagnostic_missing=missing,
                snapshot_id=request.snapshot_id,model_sha256=request.model_sha256,scene_sha256=request.scene_sha256,
                budget_s=request.budget_s,start_joints=list(request.start_joints),goal_joints=list(request.goal_joints),
                path_vertices=len(obj.geometric_path.points),
                input_identity=query_identity(request,deserialize_message(bytes(request.scene_cdr),PlanningScene)),
                downstream_certificates=descendants.get(obj.request_id,[])))
    if pending:
        errors.append(dict(reason='UNTERMINATED_RPC',ids=[k[1] for k in pending]))
    for row in calls:
        row['selection_class'] = classify(row['success'],row['reason'],row['downstream_certificates'],certificates)
    selected, bins = select_edges(calls)
    inputs=output/'edge_inputs'; (inputs/'payloads').mkdir(parents=True)
    def store(raw,suffix):
        name='payloads/'+digest(raw)+suffix+'.gz'; target=inputs/name
        if not target.exists(): target.write_bytes(gzip.compress(raw,mtime=0))
        return name
    urdf=(run/'runtime/robot.urdf').read_bytes();srdf=(run/'runtime/robot.srdf').read_bytes()
    model=digest(urdf+srdf)
    entries=[]; indexed={r['file']:r for r in journal}
    for row in selected:
        if row['model_sha256']!=model: raise ValueError('MODEL_HASH_MISMATCH')
        entries.append(dict(run=str(run),original_request_id=row['rpc_id'],snapshot_id=row['snapshot_id'],
            input_identity=row['input_identity'],category=row['selection_class'],
            request=store(boundary_bytes(root,indexed[row['request_file']]),'.request.cdr'),
            original_response=store(boundary_bytes(root,indexed[row['response_file']]),'.response.cdr'),
            request_sha256=row['request_sha256'],original_success=row['success'],original_complete=row['complete'],
            original_reason=row['reason'],budget_s=row['budget_s'],owner_request_id=row['owner_request_id'],
            model_sha256=model,scene_sha256=row['scene_sha256'],source_request=str(root/row['request_file']),
            consumers=row['consumers']))
    manifest=dict(schema='connection-replay-inputs-v1',selected=entries,errors=errors,capture_complete=not errors,
        workload_complete=not errors,scope='Frozen P0-P2 finite stratified sample, not general class coverage',
        class_gates={str(b['box'])+':'+b['category']:dict(distinct=b['available'],selected=b['selected'],
            outcome='sampled' if b['selected'] else 'empty_no_backfill') for b in bins},
        runs=[dict(run=str(run),model_sha256=model,urdf=store(urdf,'.urdf'),srdf=store(srdf,'.srdf'),
            resources=model_resources(urdf),journal_sha256=digest(raw_journal),call_count=len(calls))],selection_bins=bins)
    (inputs/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    for name,rows in [('connection_breakdown',calls),('certificate_ledger',list(certificates.values()))]:
        (output/(name+'.jsonl')).write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
    summary=dict(execution_authorized=False,source=str(run),journal_sha256=digest(raw_journal),
        source_traces=[dict(path=t[3],sha256=t[4]) for t in traces.values()],
        connections=len(calls),certificates=len(certificates),selected_edges=len(entries),selection_bins=bins,errors=errors,
        rejection_totals={f:sum(r['diagnostics'].get(f,0) for r in calls) for f in REJECTIONS},
        terminal_reasons=dict(Counter(r['reason'] for r in calls)),
        diagnostics_missing_calls=sum(bool(r['diagnostic_missing']) for r in calls),
        rpc_sum_s=sum(r['rpc_wall_s'] for r in calls),backend_sum_s=sum(r['backend_elapsed_s'] for r in calls),
        native_phase_sums={f:sum(r['diagnostics'].get(f,0) for r in calls) for f in
            ('initialization_s','endpoint_check_s','pipeline_s','output_check_s')},
        caveats=['Counts are first rejection per checked state, not first cause of entire failed query.',
            'First geometry time is solver return, not the internal first-solution callback.',
            'Dependency sets can include unused attempts; no claim every retained edge is in the final curve.',
            'RPC minus backend is an unseparated serialization/transport/wait interval.'])
    (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    return summary


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args(); result=recover(args.run.resolve(),args.output.resolve())
    print(json.dumps({k:result[k] for k in ('connections','certificates','selected_edges','diagnostics_missing_calls','errors')}))
