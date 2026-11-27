#!/usr/bin/env python3
"""Join the captured failed Prepare trace to its exact native boundary window."""
import argparse
from collections import Counter, defaultdict
import hashlib
import importlib.util
import json
from pathlib import Path
import re


def load(path, name):
    spec=importlib.util.spec_from_file_location(name,path);module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module);return module


def histogram(rows, field):
    return dict(Counter(str(row[field]) for row in rows))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();here=Path(__file__).resolve().parent;base=here.parents[1]
    campaign=load(base/'engineering/campaign_report.py','terminal_campaign')
    interval=load(here.parent/'analysis_prepare/analyze_completed_prepare.py','terminal_interval')
    bundle=json.loads((base/'contract/dispatch_bundle.json').read_text());e=campaign.Evidence(bundle['workspace'])
    e.bytes(Path(__file__));e.bytes(base/'engineering/campaign_report.py')
    e.bytes(here.parent/'analysis_prepare/analyze_completed_prepare.py')
    capture=e.json(here/'capture.json')
    for row in capture['sources']:
        raw=e.bytes(row['snapshot'])
        if hashlib.sha256(raw).hexdigest()!=row['sha256'] or len(raw)!=row['bytes']:
            raise ValueError('CAPTURE_SNAPSHOT_DRIFT')
    from luggage_msgs.srv import PrepareJointOperationV2
    request=e.record(here,capture['request'],PrepareJointOperationV2.Request)
    response=e.record(here,capture['response'],PrepareJointOperationV2.Response)
    trace=e.json(here/'trace.json')
    if response.success or response.reason!='SEARCH_INCOMPLETE' or json.loads(response.trace_json)!=trace:
        raise ValueError('TERMINAL_RESPONSE_TRACE_BINDING_FAILED')
    native=e.json(here/'native_events.json');events=native['events']
    journal_binding=e.json(here/'journal_capture.json')
    raw=e.bytes(here/'prepare_boundaries_terminal.jsonl')
    if hashlib.sha256(raw).hexdigest()!=journal_binding['snapshot_sha256']:
        raise ValueError('JOURNAL_WINDOW_DRIFT')
    journal=[json.loads(x) for x in raw.splitlines()]
    start,end=capture['request']['wall_monotonic'],capture['response']['wall_monotonic']
    if any(not start<=r['monotonic_ns']/1e9<=end for r in journal):
        raise ValueError('OUTSIDE_CAPTURED_TERMINAL_WINDOW')
    def single(tag):
        rows=[x for x in trace if x[0]==tag]
        if len(rows)!=1:raise ValueError('ONE_TRACE_TAG_REQUIRED:'+tag)
        return rows[0]
    accounting=single('candidate_accounting')[1];completion=single('search_completion')[1]
    admissions={x[1]:x[2] for x in trace if x[0]=='bound_placement_admission'}
    groups=defaultdict(list)
    for row in trace:
        if row[0]=='timing_interval':groups[(row[1],row[2])].append(row)
    union=e.records.interval_union
    stages=[]
    for (scope,stage),rows in groups.items():
        spans=[(x[3],x[4]) for x in rows]
        stages.append(dict(scope=scope,stage=stage,calls=len(rows),
            **interval.account(spans,start,end,union)))
    stages.sort(key=lambda x:-x['covered_union_s'])
    # Materialization and its screening share the slot unit. The following
    # terminal branch decision supplies the candidate identity; no nearest-time guess.
    candidates=[];current=None
    decisions={'candidate_prefilter_rejected':'geometry_prefilter_rejected',
               'candidate_prefilter_deferred':'time_deferred','candidate_scheduled':'native_candidate'}
    for row in trace:
        if row[0]=='timing_interval' and row[1:3]==['candidate_preparation','candidate_scenes']:
            if current is not None:raise ValueError('MATERIALIZATION_WITHOUT_DECISION')
            current=dict(slot_id=row[6],scene_interval=[row[3],row[4]],scene_s=row[4]-row[3])
        elif row[0]=='timing_interval' and row[1:3]==['candidate_preparation','candidate_prefilter']:
            if current is None or current['slot_id']!=row[6]:raise ValueError('PREFILTER_SLOT_JOIN_FAILED')
            current.update(prefilter_interval=[row[3],row[4]],prefilter_s=row[4]-row[3])
        elif row[0] in decisions:
            if current is None or 'prefilter_interval' not in current:
                raise ValueError('BRANCH_DECISION_WITHOUT_MATERIALIZATION')
            identity=row[1];branch=accounting['branches'][identity]
            if branch['status']!=decisions[row[0]] or branch['slot_id']!=current['slot_id']:
                raise ValueError('ACCOUNTING_BRANCH_JOIN_FAILED')
            detail=admissions[identity]
            if not detail['accepted']:raise ValueError('MATERIALIZED_WITHOUT_ADMISSION')
            current.update(candidate_id=identity,status=branch['status'],admission_reason=detail['reason'],
                geometry_digest=detail['geometry_digest'],settled_box_pose_container=detail['admission_inputs']['settled_box_pose_container'],
                measured_dimensions_wdh=detail['admission_inputs']['attachment']['measured_dimensions_wdh'])
            if row[0]=='candidate_prefilter_rejected':current['prefilter_evidence']=row[2]
            candidates.append(current);current=None
    if current is not None or len(candidates)!=380:raise ValueError('MATERIALIZED_COUNT_MISMATCH')
    counts=Counter(x['status'] for x in candidates)
    if counts!=Counter(geometry_prefilter_rejected=365,native_candidate=13,time_deferred=2):
        raise ValueError('MATERIALIZED_STATUS_COUNTS_MISMATCH')
    native_ids={x['candidate_id'] for x in candidates if x['status']=='native_candidate'}
    locals_=[x for x in events if x['kind']=='local']
    if len(locals_)!=len(native_ids) or {x['candidate_id'] for x in locals_}!=native_ids:
        raise ValueError('NATIVE_CREDIT_CANDIDATE_IDENTITY_MISMATCH')
    decision_costs={}
    for status in sorted(counts):
        members=[x for x in candidates if x['status']==status]
        decision_costs[status]=dict(count=len(members),scene_union_s=union([x['scene_interval'] for x in members]),
                                  prefilter_union_s=union([x['prefilter_interval'] for x in members]))
    categories={name:[(x[3],x[4]) for x in groups[(scope,name)]] for scope,name in
                [('candidate_preparation','candidate_scenes'),('candidate_preparation','candidate_prefilter'),
                 ('native_planner','carry_connection')]}
    overlaps={a+'__'+b:union(categories[a])+union(categories[b])-union(categories[a]+categories[b])
              for i,a in enumerate(categories) for b in list(categories)[i+1:]}
    other_intervals=[(r[3],r[4]) for (scope,name),rows in groups.items()
                     if (scope,name)!=('root','whole_preparation') for r in rows]
    all_native=[(r['start'],r['end']) for r in events]
    carry_times=groups[('native_planner','carry_connection')]
    carry_budgets=[x for x in trace if x[0]=='carry_branch_budget']
    misses={x[0] for x in trace if len(x)>1 and x[1]=='CARRY_CONNECTION_MISS'}
    if len(carry_times)!=25 or len(carry_budgets)!=25:raise ValueError('EXACT_CARRY_COUNT_FAILED')
    branches=[]
    for budget,time_row in zip(carry_budgets,carry_times):
        branch_id=budget[1]
        if branch_id not in misses:raise ValueError('CARRY_TERMINAL_MISSING')
        candidate=next(x for x in native_ids if branch_id.startswith(x+':'))
        if time_row[6]!=candidate:raise ValueError('CARRY_CANDIDATE_JOIN_FAILED')
        prefix=request.request_id+':'+branch_id+':carry:'
        selected=[x for x in events if x['request_id'].startswith(prefix)]
        if any(not time_row[3]<=x['start']<=x['end']<=time_row[4] for x in selected):
            raise ValueError('NATIVE_INTERVAL_OUTSIDE_CARRY_PARENT')
        phases={}
        for phase in ('plane','outside','inside'):
            members=[x for x in selected if re.search(':'+phase+r':rpc:\d+$',x['request_id'])]
            phases[phase]=dict(calls=len(members),results=histogram(members,'reason'),
                host_union_s=union([(x['start'],x['end']) for x in members]),
                failed_last_contacts=dict(Counter(x['diagnostics'].get('last_contact','') for x in members if not x['success'])),
                checked_states_sum=sum(x['checked_states'] for x in members))
        if [phases[p]['calls'] for p in phases]!=[72,6,6]:raise ValueError('APERTURE_ATTEMPT_MATRIX_CHANGED')
        branches.append(dict(branch_id=branch_id,candidate_id=candidate,carry_host_s=time_row[4]-time_row[3],
            available_branch_attempts=budget[2],allocated_s=budget[3],work_deadline=budget[4],
            ended_before_work_deadline_s=budget[4]-time_row[4],phases=phases,
            connection_calls=sum(x['kind']=='connection' for x in selected)))
    for candidate in candidates:
        matches=[x for x in events if x['candidate_id']==candidate['candidate_id']]
        candidate['native_calls']=dict(Counter(x['kind'] for x in matches))
        candidate['carry_branches']=[x['branch_id'] for x in branches if x['candidate_id']==candidate['candidate_id']]
    phases={}
    for phase in ('plane','outside','inside'):
        members=[x for x in events if x['kind']=='aperture_ik' and re.search(':'+phase+r':rpc:\d+$',x['request_id'])]
        phases[phase]=dict(calls=len(members),results=histogram(members,'reason'),
            failed_last_contacts=dict(Counter(x['diagnostics'].get('last_contact','') for x in members if not x['success'])))
    for name in ('preparation.py','candidate_geometry.py','scenes.py','endpoints.py','planner.py','aperture.py','search_schedule.py'):
        e.bytes(Path(bundle['workspace'])/'src/luggage_planning/luggage_planning/joint_operation'/name)
    driver=e.json(here/'driver_manifest.json')
    result=dict(schema='seed0-terminal-boundary-diagnosis-v1',request_id=request.request_id,
        driver_reason=driver['reason'],completed_boxes=len(driver['completed_boxes']),response_reason=response.reason,
        request_budget_s=request.budget_s,request_host_s=end-start,
        driver_prepare_stage=next(x for x in driver['stages'] if x['stage']=='box4_prepare'),
        failure_capture=next(x for x in driver['stages'] if x['stage']=='failure_stationary_capture'),
        search_completion=completion,accounting={k:v for k,v in accounting.items() if k not in ('positions','poses','branches')},
        admission_reasons=dict(Counter(x['reason'] for x in admissions.values())),
        journal_counts=dict(Counter(x['boundary'] for x in journal)),stage_union_accounts=stages,
        materialization_decision_costs=decision_costs,selected_stage_overlap_s=overlaps,
        selected_stage_combined_union_s=union(sum(categories.values(),[])),
        all_non_whole_stage_union_s=union(other_intervals),all_native_boundary_union_s=union(all_native),
        first_local_request_since_prepare_s=min(x['start'] for x in locals_)-start,
        candidates=candidates,carry_branches=branches,aperture_phase_summary=phases,native_summary=native['summary'],
        certifications=sum(x['kind']=='certification' for x in events),
        missing_witness='No tried outside/plane/inside tuple passed all three IK checks, so no aperture edge/whole carry path reached timing or certification.',
        limits='NO_VALID_IK plus last_contact does not enumerate all IK rejection causes or prove target/continuous-space infeasibility; last_contact can persist on a later successful response.',
        controls=interval.self_check(union),inputs={**native['inputs'],**e.sources})
    with args.output.open('x') as stream:json.dump(result,stream,indent=2);stream.write('\n')
    print(json.dumps({k:result[k] for k in ('request_host_s','first_local_request_since_prepare_s','materialization_decision_costs','selected_stage_overlap_s','selected_stage_combined_union_s','all_non_whole_stage_union_s','all_native_boundary_union_s','aperture_phase_summary')},indent=2))


if __name__=='__main__':main()
