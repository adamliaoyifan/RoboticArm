import json,subprocess,time,xml.etree.ElementTree as ET
from pathlib import Path
E=Path('docs/status/evidence/final_qualification/20261119/window_repair');out=E/'offline';out.mkdir()
files=json.loads(Path('docs/status/evidence/final_qualification/20261119/reference_repair/offline/test_files.json').read_text())+['scripts/production/test_packing_diagnosis_parameters.py','scripts/production/test_qualification_campaign.py','scripts/production/test_failure_window.py'];(out/'test_files.json').write_text(json.dumps(files,indent=2))
base=['scripts/production/run.sh','python3','scripts/production/test_source.py'];results=[]
for label,extra in [('collect',['--collect-only','-q']),('execute',['-q','--junitxml',str(out/'execute.xml')])]:
 cmd=base+extra+files;begin=time.monotonic()
 with (out/(label+'.log')).open('w') as f:r=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
 rec=dict(argv=cmd,exit_code=r.returncode,elapsed_s=time.monotonic()-begin);(out/(label+'.json')).write_text(json.dumps(rec,indent=2));results.append(rec);print(label,r.returncode,flush=True)
 if r.returncode:raise SystemExit(r.returncode)
ids=[s.strip() for s in (out/'collect.log').read_text().splitlines() if '::' in s and not s.startswith(' ')]
(out/'collected_ids.json').write_text(json.dumps(ids,indent=2))
elements=list(ET.parse(out/'execute.xml').getroot().iter('testcase'));parents=[x for x in elements if '[' not in x.attrib.get('name','') or not x.attrib['name'].endswith(')')]
print('collected',len(ids),'xml',len(elements),'bad',sum(len(list(x))>0 for x in elements))
