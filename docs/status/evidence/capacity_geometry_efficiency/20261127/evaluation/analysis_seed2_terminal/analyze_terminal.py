#!/usr/bin/env python3
"""Recompute closed seed2 terminal timings and identities, with no node or RPC."""
import argparse
from collections import Counter,defaultdict
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time
import traceback
import zipfile

sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent
KINDS=('local','connection','aperture_ik','atlas_ik','certification')


def sha(raw):return hashlib.sha256(raw).hexdigest()


def save(path,data):
    with path.open('x') as stream:
        json.dump(data,stream,indent=2,allow_nan=False)
        stream.write('\n')


def union(intervals):
    merged=[]
    for a,b in sorted(intervals):
        if b<a:raise ValueError('REVERSED_INTERVAL')
        if merged and a<=merged[-1][1]:merged[-1][1]=max(b,merged[-1][1])
        else:merged.append([a,b])
    return sum(b-a for a,b in merged)


def account(intervals,start,end):
    clipped=[(max(a,start),min(b,end)) for a,b in intervals if min(b,end)>max(a,start)]
    covered=union(clipped)
    return dict(window_s=end-start,union_s=covered,
        overlap_s=sum(b-a for a,b in clipped)-covered,uncovered_s=max(0.,end-start-covered))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',default='result.json')
    parser.add_argument('--attempt',default='attempt_01.json')
    args=parser.parse_args();out=HERE/args.output;attempt=HERE/args.attempt
    if out.exists() or attempt.exists() or out.parent!=HERE or attempt.parent!=HERE:
        raise ValueError('NEW_LOCAL_OUTPUTS_REQUIRED')
    started=time.monotonic();log=dict(status='running',command=sys.argv,inputs={})
    try:
        for path in sorted(HERE.rglob('*')):
            if path.is_file() and (path.suffix in ('.zip','.jsonl') or path.name in
                ('capture.json','driver_manifest.json','run_manifest.json','analyze_terminal.py') or path.parent.name=='sources'):
                log['inputs'][str(path.relative_to(HERE))]=sha(path.read_bytes())
        capture=json.loads((HERE/'capture.json').read_bytes())
        for row in capture['sources']:
            assert log['inputs'].get(row['snapshot'],sha((HERE/row['snapshot']).read_bytes()))==row['sha256']
        spec=importlib.util.spec_from_file_location('terminal_record_decoder',HERE/'sources/evidence.py')
        evidence=importlib.util.module_from_spec(spec);spec.loader.exec_module(evidence)
        archive=zipfile.ZipFile(HERE/'payloads.zip')
        def raw(row):
            payload=archive.read('objects/'+row['sha256'])
            assert len(payload)==row['bytes'] and sha(payload)==row['sha256']
            return payload
        def decode(row,kind=None):return evidence.decode(raw(row),kind or row['ros_type'])
        driver=json.loads((HERE/'driver_manifest.json').read_bytes());rows=driver['records']
        journal=[json.loads(line) for line in (HERE/'boundaries.jsonl').read_bytes().splitlines()]
        stage=driver['stages'][0];start=stage['begin'];end=start+stage['elapsed_s']
        selected=lambda suffix:[r for r in rows if r['file'].endswith(suffix)]
        reqs=selected('_prepare_request.cdr');reps=selected('_prepare_response.cdr')
        assert len(reqs)==len(reps)==1
        request,response=decode(reqs[0]),decode(reps[0]);trace=json.loads(response.trace_json)
        a,b=reqs[0]['wall_monotonic'],reps[0]['wall_monotonic']
        assert not response.success and response.reason=='SEARCH_INCOMPLETE'
        by_tag=defaultdict(list)
        for row in trace:by_tag[row[0]].append(row)
        single=lambda tag:by_tag[tag][0] if len(by_tag[tag])==1 else (_ for _ in ()).throw(ValueError('SINGLE_REQUIRED:'+tag))
        finish=single('search_finished')[1]
        intervals=[(r[3],r[4]) for r in by_tag['timing_interval']]
        grouped=defaultdict(list)
        for r in by_tag['timing_interval']:grouped[(r[1],r[2])].append(r)
        native=[r for r in journal if r['boundary'].rsplit('_',1)[0] in KINDS]
        last_native=max(r['monotonic_ns']/1e9 for r in native)
        windows=dict(request=(a,b),terminal_tail=(last_native,finish))
        stages=[]
        for (scope,name),records in grouped.items():
            ts=[(r[3],r[4]) for r in records]
            stages.append(dict(scope=scope,stage=name,calls=len(records),outcomes=dict(Counter(r[5] for r in records)),
                windows={k:account(ts,*w) for k,w in windows.items()}))
        stages.sort(key=lambda row:-row['windows']['request']['union_s'])
        boundary_counts=Counter(r['boundary'] for r in journal)
        prefilters=[]
        for row in journal:
            if row['boundary'] in ('local_candidate_prefilter','local_prefilter'):
                prefilters.append(dict(boundary=row['boundary'],source=row['file'],**json.loads(raw(row))))
        prefilter_summary={}
        for layer in ('local_candidate_prefilter','local_prefilter'):
            members=[r for r in prefilters if r['boundary']==layer]
            collision_pairs=Counter((c['phase'],c['object_id']) for r in members for c in r['collisions'])
            prefilter_summary[layer]=dict(records=len(members),reasons=dict(Counter(r['reason'] for r in members)),
                native_submitted=dict(Counter(str(r['native_submitted']) for r in members)),
                collision_record_count=sum(bool(r['collisions']) for r in members),
                collision_pairs=[dict(phase=k[0],object_id=k[1],count=v) for k,v in collision_pairs.items()])
        accounting=single('candidate_accounting')[1]
        completion=single('search_completion')[1]
        assert completion['consumed']['native']==len(by_tag['candidate_scheduled'])==boundary_counts['local_request']
        opened=json.loads(raw(selected('_pickup_recovery_opened.json.cdr')[0]))
        settings=json.loads(raw(selected('_pickup_recovery_settings.json.cdr')[0]))
        recovery_start=opened['deadline_monotonic']-settings['total_recovery_budget_s']
        goal_rows=selected('_pickup_extra_view_goal.cdr');result_rows=selected('_pickup_extra_view_result.cdr')
        progress_rows=selected('_pickup_recovery_progress.json.cdr')
        assert len(goal_rows)==len(result_rows)==len(progress_rows)
        action_records=[];goals=[]
        for gr,rr,pr in zip(goal_rows,result_rows,progress_rows):
            assert gr['wall_monotonic']<rr['wall_monotonic']<pr['wall_monotonic']
            g,w=decode(gr),decode(rr);p=json.loads(raw(pr));goals.append(g)
            assert (g.pickup_task_id,g.preparation.domain_sha256,g.preparation.query_id)==(p['task_id'],p['domain_sha256'],p['query_id'])
            action_records.append(dict(request_id=g.preparation.request_id,task_request_id=g.preparation.task_request_id,
                task_id=g.pickup_task_id,domain_sha256=g.preparation.domain_sha256,query_id=g.preparation.query_id,
                goal_host_s=gr['wall_monotonic'],result_host_s=rr['wall_monotonic'],budget_s=g.budget_s,
                reason=w.result.reason,status=w.status,success=w.result.success,submitted=w.result.submitted,
                motion_terminal=w.result.motion_terminal,dispatched_motions=w.result.dispatched_motions,
                remaining_recovery_s=p['remaining_s'],source_goal=gr['file'],source_result=rr['file']))
        from luggage_msgs.srv import PreparePickupViewV2
        view_requests=[r for r in journal if r['boundary']=='pickup_view_prepare_request']
        view_responses=[r for r in journal if r['boundary']=='pickup_view_prepare_response']
        assert len(view_requests)==len(view_responses)==len(goals)
        assessments=[];view_intervals=[]
        for rq,rp,g in zip(view_requests,view_responses,goals):
            q,p=decode(rq,PreparePickupViewV2.Request),decode(rp,PreparePickupViewV2.Response)
            assert (q.request_id,q.task_request_id,q.domain_sha256,q.query_id)==(
                g.preparation.request_id,g.preparation.task_request_id,g.preparation.domain_sha256,g.preparation.query_id)
            view_intervals.append((rq['monotonic_ns']/1e9,rp['monotonic_ns']/1e9))
            for record in json.loads(p.trace_json):
                if record[0]=='observation_assessment':
                    assessments.append(dict(query_id=q.query_id,**record[1]))
        acquisition_requests=[r for r in journal if r['boundary']=='pickup_view_acquisition_request']
        acquisition_responses=[r for r in journal if r['boundary']=='pickup_view_acquisition_response']
        assert len(acquisition_requests)==len(acquisition_responses)
        acquisition_intervals=[(q['monotonic_ns']/1e9,p['monotonic_ns']/1e9)
            for q,p in zip(acquisition_requests,acquisition_responses)]
        retained=next(r for r in journal if r['boundary']=='pickup_view_context_retained.json')
        retained_record=json.loads(raw(retained))
        unavailable=[r for r in action_records if r['reason'].endswith('OWNED_UNRESOLVED_CONTACT_UNAVAILABLE')]
        physical=lambda probe:json.dumps(dict(domain=probe.domain_sha256,model=probe.contact_model_hash,
            center=list(probe.center_uv_top_m),yaw=probe.yaw_rad,footprint=list(probe.footprint_uv_top_m),
            unproven=probe.unproven_cell_count),sort_keys=True)
        probes={p.query_id:p for p in response.unresolved_contacts}
        assert len(probes)==len(response.unresolved_contacts)
        assert [r['query_id'] for r in action_records]==[p.query_id for p in response.unresolved_contacts]
        physical_counts=Counter(physical(p) for p in response.unresolved_contacts)
        action_intervals=[(r['goal_host_s'],r['result_host_s']) for r in action_records]
        search_phases=by_tag['search_phase']
        empty_frontier=[r for r in by_tag['placement_frontier_progress'] if all(r[3].get(k)==0 for k in
            ('proposed','rejected','raw_generated','admission_checks','buffered')) and r[3].get('pending') is None]
        enum_tags=('placement_attempt','contact_round','placement_frontier_progress','bound_placement_admission',
            'candidate_prefilter_rejected','candidate_prefilter_deferred','candidate_scheduled','incumbent','certified_layout_score')
        search=dict(response_success=response.success,response_reason=response.reason,response_elapsed_s=response.elapsed_s,
            request_id=request.request_id,request_budget_s=request.budget_s,candidate_limit=request.candidate_limit,
            trace_rows=len(trace),timing_records=len(intervals),search_finished_host_s=finish,
            request_to_search_finished_s=finish-a,search_finished_to_response_s=b-finish,
            completion=completion,search_evidence=single('preparation_search_evidence')[1],
            candidate_accounting={k:v for k,v in accounting.items() if k not in ('positions','poses','branches')},
            outstanding_rpc=single('outstanding_rpc_at_response')[1],
            trace_counts={k:len(by_tag[k]) for k in enum_tags},search_phases=search_phases,
            frontier_zero_work_records=len(empty_frontier),frontier_zero_work_not_exhausted=sum(not r[3]['exhausted'] for r in empty_frontier),
            native={k:{d:boundary_counts[k+'_'+d] for d in ('request','response','terminal')} for k in KINDS},
            last_native_boundary_host_s=last_native,terminal_tail_s=finish-last_native,
            timing_union={k:account(intervals,*w) for k,w in windows.items()},stages=stages,
            prefilters=prefilter_summary)
        recovery=dict(opened=opened,settings=settings,request_count=len(goals),
            reason_counts=dict(Counter(r['reason'] for r in action_records)),
            unique_task_domain_count=len({(r['task_id'],r['task_request_id'],r['domain_sha256']) for r in action_records}),
            unique_request_ids=len({r['request_id'] for r in action_records}),unique_query_ids=len(probes),
            unique_physical_probe_signatures=len(physical_counts),
            physical_probe_multiplicities=sorted(physical_counts.values(),reverse=True),
            all_actions_match_ordered_initial_probes=True,
            all_zero_dispatch=all(not r['submitted'] and r['dispatched_motions']==0 for r in action_records),
            action_statuses=dict(Counter(str(r['status']) for r in action_records)),
            action_union=account(action_intervals,recovery_start,end),
            owner_prepare_union=account(view_intervals,recovery_start,end),
            retained_acquisition_union=account(acquisition_intervals,recovery_start,end),
            combined_nested_union=account(action_intervals+view_intervals+acquisition_intervals,recovery_start,end),
            retained_acquisition_requests=len(acquisition_requests),
            retained_acquisition_response_sha_counts=dict(Counter(r['sha256'] for r in acquisition_responses)),
            context_retained_host_s=retained['monotonic_ns']/1e9,context_record=retained_record,
            first_unavailable_host_s=unavailable[0]['goal_host_s'] if unavailable else None,
            first_unavailable_since_context_record_s=unavailable[0]['goal_host_s']-retained['monotonic_ns']/1e9 if unavailable else None,
            last_remaining_recovery_s=action_records[-1]['remaining_recovery_s'],
            assessments=assessments,assessment_reason_counts=dict(Counter(r['reason'] for r in assessments)),
            missing_depth_pixels_counts=dict(Counter(str(r['missing_depth_pixels']) for r in assessments)),
            outside_image_pixels_counts=dict(Counter(str(r['outside_image_pixels']) for r in assessments)),
            excluded_region_pixels_range=[min(r['excluded_region_pixels'] for r in assessments),max(r['excluded_region_pixels'] for r in assessments)],
            actions=action_records)
        observation_suffixes=('detect_request.cdr','detect_response.cdr','pickup_continue_request.cdr','pickup_continue_response.cdr')
        result=dict(schema='seed2-terminal-offline-v1',product_revision=capture['product_revision'],
            clock='host monotonic seconds only; no ROS/simulation timestamp arithmetic',
            outer_stage=stage,partition=dict(before_prepare_request_s=a-start,prepare_request_count=len(reqs),
                prepare_request_s=b-a,nominal_prepare_budget_s=request.budget_s,
                request_boundary_over_nominal_s=b-a-request.budget_s,after_prepare_response_s=end-b,
                response_to_recovery_open_s=recovery_start-b,recovery_window_s=end-recovery_start),
            search=search,recovery=recovery,
            observation_driver_counts={s:len(selected(s)) for s in observation_suffixes},
            no_box3_execute_goal=not selected('_execute_goal.cdr'),
            controls=dict(interval_union=account([(0,10),(2,8),(8,12)],3,9)==dict(window_s=6,union_s=6,overlap_s=6,uncovered_s=0),
                native_credit_count=True,action_owner_request_identity=True,all_probe_ids_used_once=True),
            source_hashes=log['inputs'],scope='Only closed seed2 box3; source reading/deserialization, no product mutation or native/ROS/sim call.')
        save(out,result)
        log.update(status='pass',output=out.name,output_sha256=sha(out.read_bytes()))
        print(json.dumps(dict(partition=result['partition'],stop=completion,trace_counts=search['trace_counts'],
            last_native_to_finish_s=search['terminal_tail_s'],stages=[dict(stage=x['stage'],calls=x['calls'],
            total_union=x['windows']['request']['union_s'],tail_union=x['windows']['terminal_tail']['union_s']) for x in stages[:8]],
            recovery_reasons=recovery['reason_counts'],physical_probes=recovery['unique_physical_probe_signatures'],
            acquisition_unique_sha=len(recovery['retained_acquisition_response_sha_counts']),
            first_context_failure_s=recovery['first_unavailable_since_context_record_s']),indent=2))
    except Exception:
        log.update(status='failed',traceback=traceback.format_exc());raise
    finally:
        log['analysis_elapsed_host_s']=time.monotonic()-started;save(attempt,log)


if __name__=='__main__':main()
