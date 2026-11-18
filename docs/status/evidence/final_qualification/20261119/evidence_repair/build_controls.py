import json,sys,shutil
from pathlib import Path
W=Path.cwd(); E=W/'docs/status/evidence/final_qualification/20261119/evidence_repair';A=W/'docs/status/evidence/final_qualification/20261119/claude_g6';F=E/'focused02'
sys.path.insert(0,str(W/'scripts/production'))
from test_qualification_campaign import fixture_contract

def save(name,command,cases,tracked,reason='/reason',timeout=30):
 p=E/(name+'.json');p.write_text(json.dumps(dict(schema='gate-controls-v1',cwd=str(W),command=command,tracked_files=[str(x) for x in tracked],cases=cases,verdict_pointer='/verdict',reason_pointer=reason,timeout_s=timeout),indent=2));return p

def case(id,input,code,verdict,reason=None):
 expected=dict(exit_code=code,verdict=verdict)
 if reason:expected['reason_contains']=reason
 return dict(id=id,input=str(input),kind='healthy' if code==0 else 'negative',expect=expected)
# Reuse durable behavioral fixtures produced by the final focused suite.
refs=[];tracked=[W/'scripts/production/reference_capture_audit.py']
for d in sorted(F.glob('test_official_audit_applies_cont*')):
 if not (d/'command_result.json').is_file():continue
 v=json.loads((d/'command_result.json').read_text());report=json.loads(v['stdout'])
 if 'unexpected_exit' in d.name:continue # separate process-exit2 covered by actual focused CLI
 refs.append(case(d.name[-30:].replace('[','_').replace(']','_'),d/'run/manifest.json',v['exit_code'],report['verdict'],report['reasons'][0] if report['reasons'] else None))
 tracked.extend(x for x in (d/'run').rglob('*') if x.is_file())
refs.append(case('actual_seed1',A/'capacity-1/manifest.json',0,'PASS'))
tracked.extend(x for x in [A/'capacity-1/reference/summary.json',A/'capacity-1/driver/manifest.json'] if x.is_file())
save('reference_preexec_controls',['/usr/bin/python3',str(tracked[0]),'--run','{input}','--process-exit-code','1','--output','{output}'],refs,tracked,'/reasons')
old=json.loads((W/'docs/status/evidence/final_qualification/20261119/reference_repair/audit_controls02.json').read_text());old['cases'].extend(case('actual_'+n,A/n/'manifest.json',0,'PASS') for n in ['three-box','capacity-0']);(E/'reference_executed_controls.json').write_text(json.dumps(old,indent=2))
packing=[];pt=[W/'scripts/production/diagnose_packing.py',*sorted((W/'scripts/production/packing_diagnosis').glob('*.py'))]
for i,d in enumerate(sorted(F.glob('test_official_packing_cli_never*'))):
 if not (d/'command.json').is_file():continue
 v=json.loads((d/'command.json').read_text());r=json.loads((d/'result.json').read_text()); (d/'run/manifest.json').write_text('{}')
 packing.append(case('invalid_'+str(i),d/'run/manifest.json',v['exit_code'],r['verdict'],r['reason']))
 pt.extend(x for x in (d/'run').rglob('*') if x.is_file())
packing.append(case('actual_three_box',A/'three-box/manifest.json',0,'pass'))
save('packing_controls',[str(W/'scripts/production/run.sh'),'python3',str(pt[0]),'--run','{input}','--output','{output}.analysis','--archive-dir','{output}.kernel','--result-json','{output}','--render'],packing,pt,timeout=180)
# Fresh caller-owned children: immutable fixture artifacts differ from the live control file.
cases=[];ct=[W/'scripts/production/qualification_campaign.py']
matrix=[('healthy',['healthy','healthy'],0,None),('search',['search','healthy'],0,None),('capture',['capture','healthy'],1,'CASE_CAPTURE_INCOMPLETE'),('execute',['execute','healthy'],1,'CASE_EXECUTION_FAILED'),('unknown',['unknown','healthy'],1,'CASE_UNCLASSIFIED_STOP'),('missing',['missing','healthy'],1,'CASE_MANIFEST_UNAVAILABLE'),('stopped',['healthy'],1,'CAMPAIGN_STOP_REQUESTED'),('bad_control',['healthy'],1,'CAMPAIGN_CONTROL_UNAVAILABLE'),('missing_control',['healthy'],1,'CAMPAIGN_CONTROL_UNAVAILABLE'),('wrong_id',['healthy'],1,'CAMPAIGN_CONTROL_INVALID'),('drift',['healthy'],1,'CAMPAIGN_INPUT_DRIFT'),('existing',['healthy'],1,'CASE_ALREADY_EXISTS')]
for name,modes,code,reason in matrix:
 folder=E/'campaign_fixture'/name;contract,control,counter,value=fixture_contract(folder,modes)
 if name=='stopped':control.write_text(json.dumps(dict(campaign_id='fixture',state='stop')))
 if name=='bad_control':control.write_text('{bad')
 if name=='missing_control':control.unlink()
 if name=='wrong_id':control.write_text(json.dumps(dict(campaign_id='other',state='run')))
 if name=='drift':(folder/'child.py').write_text('changed')
 if name=='existing':Path(value['cases'][0]['evidence']).mkdir()
 Path(str(contract)+'.control.json').symlink_to(control)
 ct.append(folder/'child.py'); cases.append(case(name,contract,code,'PASS' if code==0 else 'BLOCKED',reason))
save('campaign_controls',['/usr/bin/python3',str(ct[0]),'--contract','{input}','--control','{input}.control.json','--output','{output}.owner','--result-json','{output}'],cases,ct)
print({n:len(json.loads((E/(n+'.json')).read_text())['cases']) for n in ['reference_preexec_controls','reference_executed_controls','packing_controls','campaign_controls']})
