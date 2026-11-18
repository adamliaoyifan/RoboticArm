import json
from pathlib import Path
W=Path.cwd();E=W/'docs/status/evidence/final_qualification/20261119/evidence_repair';F=E/'focused02'
def case(name,input,code,verdict,reason=None):
 e=dict(exit_code=code,verdict=verdict)
 if reason:e['reason_contains']=reason
 return dict(id=name,input=str(input),kind='healthy' if code==0 else 'negative',expect=e)
p=E/'reference_preexec_controls.json';c=json.loads(p.read_text())
for d in sorted(F.glob('test_official_audit_applies_co[0-9]*')):
 v=json.loads((d/'command_result.json').read_text());r=json.loads(v['stdout'])
 if v['argv'][v['argv'].index('--process-exit-code')+1]!='1':continue
 c['cases'].append(case(d.name,d/'run/manifest.json',v['exit_code'],r['verdict'],r['reasons'][0] if r['reasons'] else None));c['tracked_files'].extend(str(x) for x in (d/'run').rglob('*') if x.is_file())
p.write_text(json.dumps(c,indent=2))
p=E/'packing_controls.json';c=json.loads(p.read_text())
for d in sorted(F.glob('test_official_packing_cli_neve[0-9]*')):
 v=json.loads((d/'command.json').read_text());r=json.loads((d/'result.json').read_text());(d/'run/manifest.json').write_text('{}')
 c['cases'].append(case(d.name,d/'run/manifest.json',v['exit_code'],r['verdict'],r['reason']));c['tracked_files'].extend(str(x) for x in (d/'run').rglob('*') if x.is_file())
p.write_text(json.dumps(c,indent=2));print('preexec/packing',len(json.loads((E/'reference_preexec_controls.json').read_text())['cases']),len(c['cases']))
