"""Summarize completed occurrence rows, retaining original failure/control split."""
import collections,json
from pathlib import Path
HERE=Path(__file__).resolve().parent
folder=HERE/'matrix320_run2'
rows=[json.loads(p.read_text()) for p in sorted(folder.glob('[0-9]*/result.json'))]
summary={'rows':len(rows),'expected_rows':131,'matrix_complete':len(rows)==131,'groups':{},
 'interpretation':'Finite seeded IK continuation and direct interpolated passage validation only. Failure does not prove infeasibility. Correlated occurrences are not independent reliability trials.',
 'winding':'Raw returned joints retained; existing native IK selects nearest legal 2pi equivalent before returning. No J3 sign rejection.',
 'coverage':'IK checks FK, bounds and collision. Each connector checks original constraints and full scene at 0.01rad. Only direct_result VALID with success accepted, never fallback path.',
 'endpoint_scope':'Continuation stops at first IK or non-direct-valid segment. endpoint_legal=false means endpoint not reached/evaluated, never infeasible; original outside endpoint remains an independently known legal endpoint.',
 'originals':'Every case retains original_ik.cdr and original_connection.cdr; all attempted stage CDR retained; matrix320 failed harness attempt also retained.'}
for success in (False,True):
 group=[r for r in rows if r['original_success']==success]
 summary['groups']['original_success' if success else 'original_failure']={
  'rows':len(group),'outcomes':dict(collections.Counter(r['outcome'] for r in group)),
  'endpoint_legal':sum(r['endpoint_legal'] for r in group),'passage_validated':sum(r['passage_validated'] for r in group),
  'attempted_steps':sum(len(r['steps']) for r in group),
  'terminal_ik_reasons':dict(collections.Counter(r['steps'][-1]['ik']['reason'] for r in group if r['outcome']=='IK_INCOMPLETE_OR_NO_VALID_PROPOSAL')),
  'terminal_direct_results':dict(collections.Counter(json.loads(r['steps'][-1]['segment']['diagnostics_json']).get('direct_result') for r in group if r['outcome']=='SEGMENT_NOT_VALIDATED')),
  'large_jump_diagnostic_steps':sum(s.get('large_jump_diagnostic',False) for r in group for s in r['steps'])}
summary['first_failures']=[dict(instance_key=r['instance_key'],original_success=r['original_success'],outcome=r['outcome'],first_step=r['steps'][-1]['index'],raw_jump_rad=r['steps'][-1].get('raw_jump_rad'),ik_reason=r['steps'][-1]['ik']['reason'],segment_diagnostics=json.loads(r['steps'][-1]['segment']['diagnostics_json']) if 'segment' in r['steps'][-1] else None) for r in rows if r['outcome']!='PASSAGE_VALIDATED']
summary['occurrences']=[{k:r[k] for k in ('instance_key','original_success','required_steps','outcome','endpoint_legal','passage_validated')} for r in rows]
(HERE/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps({k:v for k,v in summary.items() if k not in ('occurrences','first_failures')},indent=2))
