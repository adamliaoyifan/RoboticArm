import sys,json,hashlib,subprocess
from pathlib import Path
W=Path.cwd();E=W/'docs/status/evidence/final_qualification/20261119/evidence_repair';original=W/'docs/status/evidence/final_qualification/20261119/claude_g6/three-box'
sys.path.insert(0,str(W/'scripts/production'))
from packing_diagnosis.evidence import driver_message
from rclpy.serialization import serialize_message
# Shadow only caller-owned bytes; no raw input is edited through a symlink.
shadow=E/'release_gap_input';shadow.mkdir()
for x in original.iterdir():
 if x.name!='driver':(shadow/x.name).symlink_to(x,target_is_directory=x.is_dir())
(shadow/'driver').mkdir();driver=json.loads((original/'driver/manifest.json').read_text());row=next(x for x in driver['records'] if x['file'].endswith('_prepare_response.cdr'))
for x in (original/'driver').iterdir():
 if x.name not in ('manifest.json',row['file']):(shadow/'driver'/x.name).symlink_to(x,target_is_directory=x.is_dir())
response=driver_message(original,row);trace=json.loads(response.trace_json)
next(x for x in trace if x[0]=='bound_placement_admission')[2]['release_gap_m']=.04
response.trace_json=json.dumps(trace);raw=serialize_message(response);(shadow/'driver'/row['file']).write_bytes(raw);row.update(bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest());(shadow/'driver/manifest.json').write_text(json.dumps(driver))
config=json.loads((E/'packing_controls.json').read_text());config['cases']=[next(x for x in config['cases'] if x['kind']=='healthy'),dict(id='release_gap_mismatch',kind='negative',input=str(shadow/'manifest.json'),expect=dict(exit_code=2,verdict='not_evaluated',reason_contains='RECORDED_RELEASE_GAP_MISMATCH'))];config['tracked_files'].extend([str(shadow/'driver/manifest.json'),str(shadow/'driver'/row['file'])]);p=E/'packing_gap_controls.json';p.write_text(json.dumps(config,indent=2))
cmd=['python3','scripts/validation/gate_controls.py','--config',str(p),'--output',str(E/'packing_gap_controls_result01')]
with (E/'packing_gap_controls01.log').open('w') as f:r=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
(E/'packing_gap_command.json').write_text(json.dumps(dict(argv=cmd,exit_code=r.returncode)));assert r.returncode==0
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
