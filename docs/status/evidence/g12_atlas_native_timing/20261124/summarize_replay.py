"""Aggregate completed finite replay without equating rejection to capacity."""
import json,collections,hashlib
from pathlib import Path
base=Path(__file__).resolve().parent
run=json.loads((base/'carry_native01/summary.json').read_text())
assert run['execution']=='complete' and run['comparison_complete'] and run['remaining_units_not_evaluated']==0
assert run['teardown_exit_codes']==[0,0]
assert run['counts']['ik']==965 and run['elapsed_s']+run['prior_wall_s']<300
assert all(c.get('passed') for c in run['controls'][1:])
geometry=json.loads((base/'plane_payload01.json').read_text());by_plane={r['plane_id']:r for r in geometry['rows']}
rows=[]
for mode in ('online','atlas'):
 calls=[r for u in run['units'] if u['mode']==mode for r in u['ik']]
 def key(tag):
  branch,suffix=tag.split(':aperture:',1)
  return branch+':aperture:'+':'.join(suffix.split(':')[:2])
 payload_clear=[r for r in calls if by_plane[key(r['request_id'])]['intersection_count']==0]
 contacts=collections.Counter(r['diagnostics']['last_contact'] for r in calls)
 rows.append(dict(mode=mode,branches=8,native_ik_calls=len(calls),complete=sum(r['complete'] for r in calls),success=sum(r['success'] for r in calls),
  reasons=dict(collections.Counter(r['native_reason'] for r in calls)),queries_with_recorded_collision=sum(bool(r['diagnostics']['last_contact']) for r in calls),
  native_elapsed_s=dict(min=min(r['native_elapsed_s'] for r in calls),max=max(r['native_elapsed_s'] for r in calls)),
  top_last_contact_counts=contacts.most_common(10),payload_clear_target_calls=len(payload_clear),
  payload_clear_last_contacts=collections.Counter(r['diagnostics']['last_contact'] for r in payload_clear).most_common(10)))
actual_bytes=sum(p.stat().st_size for p in (base/'carry_native01').rglob('*') if p.is_file())
prior=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/g12_atlas_binding_repair/20261124')
prior_bytes=sum(p.stat().st_size for p in (prior/'carry_native01').rglob('*') if p.is_file())
assert actual_bytes+prior_bytes<256*1024*1024
output=dict(schema='g12-carry-qualified-comparison-v1',comparison_execution='complete',method='qualified_for_warm_same_scene_finite_comparison',
 current_product_revision='9281eb37c0e8f174335b98dd421f5f85bd30dbeb',native_ik_total_including_prior=965,connections=0,
 elapsed_s_including_prior=run['elapsed_s']+run['prior_wall_s'],retained_native_artifact_bytes=actual_bytes+prior_bytes,
 cold_measurement=run['controls'][0],warm_positive_and_negative_controls=run['controls'][1:],modes=rows,
 target_payload_box_audit=dict(planes=192,payload_collision_witnesses=112,payload_clear_for_box_subset_only=80),
 decision='Atlas identity/activation repair is real, but these fixed carry targets have no checked legal state in either arm. Do not spend a new scored case to retest this same fact. Review collision-aware aperture target selection before live; no inference of global infeasibility or ULD full.',
 O4='completed_finite_negative_result',O5='closed_pending_carry_target_repair',product='not_evaluated_in_this_engineering_generation')
with (base/'comparison_summary.json').open('x') as stream:json.dump(output,stream,indent=2)
print(json.dumps({k:v for k,v in output.items() if k not in ('modes','cold_measurement','warm_positive_and_negative_controls')}))
