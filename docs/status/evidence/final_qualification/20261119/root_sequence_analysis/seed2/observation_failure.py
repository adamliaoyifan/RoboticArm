import sys,json
from pathlib import Path
sys.path.insert(0,'scripts/production')
from packing_diagnosis.evidence import driver_message
A=Path('docs/status/evidence/final_qualification/20261119/claude_g7/capacity-2');d=json.loads((A/'driver/manifest.json').read_text());out={}
for row in d['records']:
 if row['file'].endswith(('_failure_top_domain.cdr','_failure_detection_frame.cdr','_failure_suction_status.cdr','_failure_observation_status.cdr','_failure_self_mask_status.cdr','_failure_rgb.cdr')):
  m=driver_message(A,row);fields=m.get_fields_and_field_types();out[row['file']]=dict(sha256=row['sha256'],fields={k:str(getattr(m,k))[:2500] for k in fields if k not in ('data','detections','rays','pixels')})
p=Path(__file__).with_suffix('.json');p.write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2)[:2600])
