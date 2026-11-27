"""Describe recorded phase handoff; do not simulate an alternative scheduler."""
import hashlib,json,re
from collections import Counter
from pathlib import Path
h=Path(__file__).resolve().parent
paths=[h/'terminal_analysis.json',h/'trace.json',h/'native_events.json',h/'aperture_inputs.json']
d,t,n,a=[json.loads(p.read_text()) for p in paths]
phases=[x for x in t if x[0]=='search_phase'];upper=next(x[2] for x in phases if x[1]=='upper')
request=json.loads((h/'capture.json').read_text())['request']['wall_monotonic']
classified={}
for status in ('geometry_prefilter_rejected','native_candidate','time_deferred'):
 rows=[x for x in d['candidates'] if x['status']==status]
 classified[status]=dict(count=len(rows),phases=dict(Counter('upper' if x['scene_interval'][0]>=upper else 'floor' for x in rows)),settled_center_z_container=dict(Counter(str(x['settled_box_pose_container']['translation'][2]) for x in rows)))
events=n['events'];outside=[x for x in events if x['kind']=='aperture_ik' and ':outside:rpc:' in x['request_id']]
result=dict(search_phase_records=phases,upper_started_since_request_s=upper-request,
 upper_to_response_s=d['request_host_s']-(upper-request),
 phase_branch_cap_records=[x for x in t if len(x)>1 and x[1]=='PHASE_BRANCH_CAP'],
 floor_status_records=[x for x in t if x[0]=='floor_search_status'],
 region_opportunity_outcomes={phase:dict(Counter(x[3] for x in t if x[0]=='region_opportunity' and x[1]==phase)) for phase in ('floor','upper','floor_continuation')},
 materialized_status_phase=classified,
 used_pick_branches=dict(Counter(re.search(r':pick:(.*?):place:',x['branch_id']).group(1) for x in d['carry_branches'])),
 all_native_last_end_since_request_s=max(x['end'] for x in events)-request,
 carry_allocation_s=[min(x['allocated_s'] for x in d['carry_branches']),max(x['allocated_s'] for x in d['carry_branches'])],
 carry_elapsed_s=[min(x['carry_host_s'] for x in d['carry_branches']),max(x['carry_host_s'] for x in d['carry_branches'])],
 outside_ik=dict(calls=len(outside),all_complete=all(x['complete'] for x in outside),budgets_s=sorted({x['budget_s'] for x in outside}),checked_states_range=[min(x['checked_states'] for x in outside),max(x['checked_states'] for x in outside)],failed=sum(not x['success'] for x in outside)),
 aperture_unique_inputs=a['summary'],
 connections_by_purpose=dict(Counter('align' if x['request_id'].endswith(':align') else 'atlas_pair' if ':atlas-pair:' in x['request_id'] else 'other' for x in events if x['kind']=='connection')),
 explanation='Floor phase caps its branch credits at 32-ceil(32/5)=25 when upper work exists. Upper starts early on cap, retains the overall planning deadline, and does not exhaust its streams before that deadline. candidates() only resumes floor_continuation when floor is incomplete AND not stopped after upper returns. The time guard is false at upper return; this is neither a permanent phase flag nor expiry of the initial 80% floor-time boundary.',
 scope='Observed scheduler and fixed finite IK workload only. Faster scene copying does not by itself guarantee more floor opportunities or a carry witness.')
source=Path('/tmp/elfin-capacity-geometry-20261127/src/luggage_planning/luggage_planning/joint_operation/search_schedule.py')
paths.extend([source,Path(__file__),h/'capture.json'])
result['inputs']={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
with (h/'phase_analysis.json').open('x') as f:json.dump(result,f,indent=2);f.write('\n')
print(json.dumps({k:v for k,v in result.items() if k not in ('inputs','materialized_status_phase')},indent=2))
