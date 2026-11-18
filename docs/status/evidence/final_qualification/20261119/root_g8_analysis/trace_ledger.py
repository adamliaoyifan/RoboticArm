"""Summarize actual request/response traces, without replaying untried motion."""
import argparse,hashlib,json,sys
from collections import Counter
from pathlib import Path
sys.path.insert(0,'scripts/production')
from packing_diagnosis.evidence import driver_message

def analyze(run,output):
    output.mkdir(exist_ok=False,parents=True);driver=json.loads((run/'driver/manifest.json').read_text());out=dict(schema='recorded-sequence-ledger-v1',run=str(run),outcome=driver.get('outcome'),stop_classification=driver.get('stop_classification'),completed_boxes=driver.get('completed_boxes',[]),stages=driver['stages'],boxes=[],analysis_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),limitations=['Counts are actual recorded events, not proof of untried reachability.','Scheduled placement batches are not attempted candidates.','Missing per-candidate branch history remains unknown.','A search budget stop is not a physical-capacity proof.'])
    requests={};types=[]
    for row in driver['records']:
        if row['file'].endswith('_physics_spawn_response.cdr'):
            m=driver_message(run,row);types.append(dict(index=len(types)+1,box_id=m.box.id,measured_spawn_response_sha256=row['sha256']))
        elif row['file'].endswith('_prepare_request.cdr'):
            m=driver_message(run,row);requests[m.request_id]=dict(request_file=row['file'],request_sha256=row['sha256'],candidate_limit=m.candidate_limit,budget_s=m.budget_s,task_mode=m.placement_task_mode,measured_dimensions_wdh=[m.detection.width,m.detection.depth,m.detection.height],map_revision=m.expected_map_revision)
        elif row['file'].endswith('_prepare_response.cdr'):
            m=driver_message(run,row);trace=json.loads(m.trace_json or '[]');index=len(out['boxes'])+1
            (output/f'box{index}_trace.json').write_text(json.dumps(trace,indent=2)+'\n')
            attempt_rows=[r for r in trace if r[0]=='placement_attempt'];attempts=list(dict.fromkeys(r[2] for r in attempt_rows));admissions=[dict(candidate_id=r[1],**r[2]) for r in trace if r[0]=='bound_placement_admission'];timings={}
            for r in trace:
                if r[0]=='timing':timings[r[1]+'/'+r[2]]=timings.get(r[1]+'/'+r[2],0)+r[3]
            (output/f'box{index}_admissions.json').write_text(json.dumps(admissions,indent=2)+'\n')
            out['boxes'].append(dict(index=index,spawn=types[index-1] if len(types)>=index else None,response_file=row['file'],response_sha256=row['sha256'],success=m.success,reason=m.reason,elapsed_s=m.elapsed_s,request=requests.get(m.plan.request_id) if m.success else None,plan_digest=m.plan.plan_digest if m.success else None,pool_cardinalities=sorted(set(r[3] for r in trace if r[0]=='placement_batch')),attempt_event_count=len(attempt_rows),distinct_attempt_count=len(attempts),attempted_candidate_ids=attempts,admission_branch_count=len(admissions),admission_reasons=dict(Counter(r['reason'] or 'accepted' for r in admissions)),admission_unique_candidate_identities=len(set(r['candidate_id'].split(':')[0] for r in admissions)),search_evidence=[r[1] for r in trace if r[0]=='preparation_search_evidence'],timings_nested_s=timings,branch_budget_records=[r for r in trace if r[0] in ('preparation_budget','carry_branch_budget')]))
    # Failed responses have an empty plan; order joins retain their limited scope.
    for item,request in zip(out['boxes'],requests.values()):
        if item['request'] is None:item['request']=dict(**request,association='ordered prepare request/response records; failed response has no plan request identity')
    out['spawned_boxes']=types
    (output/'ledger.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(dict(completed=len(out['completed_boxes']),outcome=out['outcome'],stop=out['stop_classification'],boxes=[{k:b[k] for k in ('index','success','reason','distinct_attempt_count','admission_reasons')} for b in out['boxes']])))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();analyze(a.run,a.output)
