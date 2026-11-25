"""One pre-capacity projection from completed cases; hard live caps still apply."""
import hashlib,json,shutil
from pathlib import Path
r=Path(__file__).resolve().parents[1]
b=json.loads((r/'contract/dispatch_bundle.json').read_text())
owner=json.loads((r/'evaluation/main_owner/result.json').read_text())
assert owner['verdict']=='PASS', 'MAIN_NOT_PASSED'
rows=[]
for case in b['cases'][:2]:
 p=Path(case['evidence']);m=json.loads((p/'manifest.json').read_text());d=json.loads((p/'driver/manifest.json').read_text())
 assert m['capture_complete'] and not m['missing'] and m['residuals_after']==[]
 assert len(d['completed_boxes'])==case['box_count']
 files=[q for q in p.rglob('*') if q.is_file()]
 bag=sum(q.stat().st_size for q in files if q.is_relative_to(p/'sensor_window'))
 other=sum(q.stat().st_size for q in files if not q.is_relative_to(p/'sensor_window'))
 cache=m['sensor_snapshot_budget']['cache_bytes_per_buffer']
 ratios=[q.stat().st_size/cache for q in (p/'sensor_window').glob('*.db3')]
 rows.append(dict(case=case['id'],manifest_sha256=hashlib.sha256((p/'manifest.json').read_bytes()).hexdigest(),
     boxes=case['box_count'],sensor_window_bytes=bag,other_case_bytes=other,
     maximum_snapshot_storage_ratio=max([1.,*ratios]),payload_bound=m['sensor_snapshot_budget']['retained_payload_bytes_max']))
# Charge a whole measured case's non-bag bytes to EVERY future box. This is
# deliberately more conservative than dividing a three-box total by three.
# The result is an empirical projection, not a guarantee for unseen workloads.
variable_per_box=max(x['other_case_bytes'] for x in rows)
fixed=int(max(x['payload_bound'] for x in rows)*max(x['maximum_snapshot_storage_ratio'] for x in rows))
units=max(c['box_count'] for c in b['cases'][2:])
projected=fixed+units*variable_per_box
limit=min(c['disk_limit_bytes'] for c in b['cases'][2:])
free=shutil.disk_usage(r).free;reserve=b['resources']['disk_reserve_bytes']
record=dict(passed=projected<=limit and free>=limit+reserve,rows=rows,boxes=units,
    fixed_snapshot_projection_bytes=fixed,whole_case_bytes_charged_per_box=variable_per_box,
    projected_case_bytes=projected,case_limit_bytes=limit,free_bytes=free,reserve_bytes=reserve,
    limits='empirical projection; production disk/memory polling and retained failure evidence remain mandatory')
with (r/'evaluation/resource_checkpoint.json').open('x') as f:json.dump(record,f,indent=2);f.write('\n')
print(json.dumps(record));raise SystemExit(0 if record['passed'] else 1)
