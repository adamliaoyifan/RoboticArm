import json,subprocess
from pathlib import Path
W=Path.cwd();E=W/"docs/status/evidence/final_qualification/20261119/evidence_repair"
# Alternate annotations exercise the real renderer, never the original figures.
source=E/'packing_healthy01';out=E/'render_alternate';out.mkdir()
for x in source.iterdir():
 if x.suffix=='.npz' or (x.name.startswith('box') and x.suffix=='.json'):(out/x.name).symlink_to(x)
v=json.loads((source/'statistics.json').read_text());v['collision_policy']=dict(collision_margin_m=.031,vertical_collision_margin_m=.004);v['timing_reconciliation']['driver_unassigned_s']=7.125
for c in v['cases']:c['map_epoch']='87'
(out/'statistics.json').write_text(json.dumps(v));cmd=['scripts/production/run.sh','python3','-m','scripts.production.packing_diagnosis.render',str(out)]
with (E/'render_alternate.log').open('w') as f:r=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
(E/'render_alternate.command.json').write_text(json.dumps(dict(argv=cmd,exit_code=r.returncode,scope='synthetic renderer input, not product measurement')));assert r.returncode==0
m=json.loads((out/'render_metadata.json').read_text());assert m['driver_unassigned_s']==7.125 and m['collision_policy']==v['collision_policy'];assert all(c['map_epoch']=='87' and '0.031' in c['caption'] and '0.004' in c['caption'] for c in m['case_annotations']);print('gap and alternate renderer PASS')
