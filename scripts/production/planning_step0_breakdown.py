"""Read archived preparation evidence; partition wall intervals without adding nests."""
import argparse
import collections
import gzip
import hashlib
import json
import math
from pathlib import Path

NATIVE = {'local_pick','local_place','align','connection','connection_check','aperture_ik','atlas_ik','atlas_connection','certification'}


def exclusive(intervals):
    events = []
    for i, (start, end, label) in enumerate(intervals):
        if end < start or not math.isfinite(start + end):
            raise ValueError('invalid interval')
        if end > start:
            events.extend([(start, 1, i), (end, -1, i)])
    active, buckets, previous = set(), collections.defaultdict(float), None
    for stamp, change, i in sorted(events):
        if previous is not None and active:
            # Most tightly scoped measured interval wins. Deterministic ties.
            winner = min(active, key=lambda j: (intervals[j][1]-intervals[j][0], j))
            buckets[intervals[winner][2]] += stamp-previous
        (active.add if change == 1 else active.remove)(i)
        previous = stamp
    return dict(buckets)


def analyze(folder):
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import PrepareJointOperationV2, PlanSnapshotJointPathV2, ValidateRouteV2, CheckOperationLocalPhaseV1
    from connection_replay_inputs import boundary_bytes
    m = json.loads((folder/'manifest.json').read_text())
    raw = gzip.decompress((folder/'prepare_response.cdr.gz').read_bytes())
    trace = json.loads(deserialize_message(raw, PrepareJointOperationV2.Response).trace_json)
    native = [(r[3],r[4],r[2]) for r in trace if r[0]=='timing_interval' and r[1]=='batched_search' and r[2] in NATIVE]
    stages = exclusive(native)
    accounting = [(r[3],r[4],r[2]) for r in trace if r[0]=='accounting_interval']
    # Compute accounting outside native with native priority through set lengths.
    native_s = math.fsum(stages.values())
    covered = math.fsum(exclusive(native+accounting).values())
    wall = m['prepare_callback_wall_s']
    pending, connections, certifications, locals_ = {}, [], [], []
    services = {'connection':PlanSnapshotJointPathV2,
                'certification':ValidateRouteV2,'local_phase_local_phase':CheckOperationLocalPhaseV1}
    for line in (folder/'prepare/boundaries.jsonl').read_text().splitlines():
        row = json.loads(line)
        name = row['boundary']
        for prefix, service in services.items():
            if name == prefix+'_request': pending[prefix] = row
            elif name == prefix+'_response':
                request = pending.pop(prefix)
                q = deserialize_message(boundary_bytes(folder/'prepare',request),service.Request)
                r = deserialize_message(boundary_bytes(folder/'prepare',row),service.Response)
                item = dict(request_file=request['file'],response_file=row['file'],request_sha256=request['sha256'],
                    request_id=q.request_id,rpc_wall_s=(row['monotonic_ns']-request['monotonic_ns'])/1e9)
                if prefix in ('connection','connection_check'):
                    import re
                    edge = re.search(r':edge[-:]?(\d+)',q.request_id)
                    d = json.loads(r.diagnostics_json or '{}')
                    item.update(success=r.success,complete=r.complete,reason=r.reason,elapsed_s=r.elapsed_s,
                        edge='edge'+edge.group(1) if edge else 'other_or_transit',diagnostics=d,
                        max_joint_delta=float(max(abs(a-b) for a,b in zip(q.start_joints,q.goal_joints))),
                        j3_sign_change=bool(q.start_joints[2]*q.goal_joints[2]<0),
                        causal_class='not_proven_by_terminal_reason')
                    if r.reason in ('STATE_CHECK_CAP','TIMEOUT','BUDGET_EXHAUSTED'): item['causal_class']='search_budget_exhausted'
                    connections.append(item)
                elif prefix=='certification':
                    item.update(valid=r.all_valid,result=r.result,detail=r.detail,
                        service_s=r.service_time_ns/1e9,
                        legs=[dict(edge=l.edge_id,valid=l.valid,reason=l.reason,detail=l.detail,
                            leg_s=l.leg_time_ns/1e9,collision_s=l.collision_time_ns/1e9) for l in r.leg_results])
                    certifications.append(item)
                else:
                    item.update(phase=r.phase,branches=len(r.branches),complete=r.complete,reason=r.reason,
                        elapsed_s=r.elapsed_s,diagnostics=json.loads(r.diagnostics_json or '{}'))
                    locals_.append(item)
    def group(rows, key):
        groups={}
        for r in rows:
            name=str(key(r)); v=groups.setdefault(name,dict(count=0,rpc_wall_s=0.,backend_s=0.))
            v['count']+=1;v['rpc_wall_s']+=r['rpc_wall_s'];v['backend_s']+=r.get('elapsed_s',r.get('service_s',0.))
        return groups
    count_valid=sum(r['valid'] for r in certifications)
    enqueued=[r for r in trace if r[0]=='work_enqueued' and r[2]=='certify']
    valid_results=[r for r in trace if r[0]=='work_result' and r[2]=='certification' and r[3]=='valid']
    result=dict(revision=m['revision'],response_sha256=hashlib.sha256(raw).hexdigest(),wall_s=wall,
        native_stage_exclusive_s=stages,native_stage_union_s=native_s,accounting_outside_native_s=covered-native_s,
        client_and_wait_s=wall-covered,closure_error_s=native_s+(covered-native_s)+(wall-covered)-wall,
        connections=connections,connection_groups=group(connections,lambda r:(r['edge'],r['success'],r['reason'])),
        certification_groups=group(certifications,lambda r:('valid' if r['valid'] else r['detail'])),
        certifications=certifications,local_calls=locals_,local_groups=group(locals_,lambda r:(r['phase'],r['reason'])),
        certificate_counts=dict(enqueued=len(enqueued),submitted=len(certifications),valid=count_valid,
            rejected=len(certifications)-count_valid,unique_valid_work_results=len(valid_results)),
        schedule=m['decision_metrics'].get('schedule'),
        all_work_keys=[dict(candidate=r[4],stage=r[2],witness=r[7],attempt=r[8]) for r in trace if r[0]=='work_enqueued'],
        selected=m['decision_metrics'].get('selected'),
        local_only_gross_ceiling_s=stages.get('local_place',0.),
        all_local_and_ik_gross_ceiling_s=sum(stages.get(k,0.) for k in ('local_place','local_pick','aperture_ik','atlas_ik')),
        causal_extended_ceiling_s=None,
        instrumentation_gaps=['Local native response has aggregate elapsed only: contact/transit/continuous IK, scene initialization and collision CPU are not separately instrumented.',
            'Terminal connection failure and J3 sign change do not prove branch mismatch or kinematic unreachability.',
            'Candidate-level counterfactual skip cost is unavailable; extended T_ceiling cannot treat all failed connections or all client residual as removable.'])
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--archive',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():raise ValueError('preserve prior analysis')
    report={'scope':'existing archive; no new motion search or execution','units':{},'certificate_arithmetic':[]}
    for seed in range(3):
        for v in ('A','B'):
            key=f'seed{seed}_{v}';report['units'][key]=analyze(a.archive/key)
            print(key,report['units'][key]['certificate_counts'],flush=True)
        av,bv=(report['units'][f'seed{seed}_{v}'] for v in ('A','B'))
        ac,bc=(x['certificate_counts'] for x in (av,bv))
        report['certificate_arithmetic'].append(dict(seed=seed,valid_delta=bc['valid']-ac['valid'],
            submitted_delta=bc['submitted']-ac['submitted'],rejected_delta=bc['rejected']-ac['rejected'],
            proven_equivalent_dedup_count=0,unsubmitted_reason='BRANCHES_CAP with different completed searches; not proven equivalent elimination'))
    a.output.write_text(json.dumps(report,indent=2)+'\n')

if __name__=='__main__':main()
