"""Audit this frozen finite comparison, without enlarging its domain."""
import hashlib,json
from pathlib import Path
R=Path(__file__).resolve().parent
freeze=json.loads((R/'matrix_freeze.json').read_text())
assert hashlib.sha256((R/'camera_origins.json').read_bytes()).hexdigest()==freeze['sha256']
m=json.loads((R/'camera_origins.json').read_text())
n=json.loads((R/'native_partial05/manifest.json').read_text())
a=json.loads((R/'scene_identity.json').read_text())
assert m['complete'] and len(m['cells'])==5 and m['pure_refinements']==4
assert len(m['floor_keys'])==len({tuple(k) for k in m['floor_keys']})==240
assert n['controls_qualified'] and n['complete'] and len(n['calls'])==2
assert n['child_exit']==0 and n['teardown']=='owned native child stopped'
assert [c['case'] for c in n['calls']]==freeze['native_candidate_order']
assert a['semantic_fields_equal']
assert n['stable_mapped_files'] and n['mapped_elf_files']
for call in n['calls']:
 assert call['success'] and call['complete']
 case=next(c for c in m['cells'] if c['case']==call['case'])
 assert case['predicted_visible_floor']>125
 for kind in ('request','response'):
  raw=(R/'native_partial05'/(call['case']+'_'+kind+'.cdr')).read_bytes()
  assert hashlib.sha256(raw).hexdigest()==call[kind+'_sha256']
result=dict(task_execution='complete',finite_intent_improvement='found_and_native_guarded',
 pure_refinements=4,native_plan_requests=2,physical_actions=0,scored_units=0,
 map_acquisitions=0,admission_calls=0,live_coverage='not_evaluated',
 full_goal_complete=False,baseline_floor_visible=125,denominator=240,
 guarded=[dict(case=c['case'],reason=c['reason'],elapsed_s=c['elapsed_s'],
   floor_visible=next(r['predicted_visible_floor'] for r in m['cells'] if r['case']==c['case'])) for c in n['calls']],
 pre_request_failures=4,old_verdicts_unchanged=True)
(R/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result))
