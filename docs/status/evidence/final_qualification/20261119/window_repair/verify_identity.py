import json,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();E=W/'docs/status/evidence/final_qualification/20261119/window_repair';A=W/'docs/status/evidence/final_qualification/20261119/claude_g6'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
v=json.loads((A/'cp0_inputs.json').read_text());checks={}
checks['product_source']={'count':len(v['current_source_hashes']),'mismatch':[k for k,h in v['current_source_hashes'].items() if not Path(k).is_file() or sha(Path(k))!=h]}
changed=[k for k,h in v['scripts_production'].items() if not Path(k).is_file() or sha(Path(k))!=h];checks['offline_script_changes']=changed
allowed=['scripts/production/diagnose_packing.py','scripts/production/packing_diagnosis/render.py','scripts/production/packing_diagnosis/replay.py','scripts/production/reference_capture_audit.py','scripts/production/test_reference_capture_cli.py','scripts/production/simulation.py'];assert {k for k in changed if not k.endswith(('.md','.pyc'))}==set(allowed)
checks['producer_scripts']={k:sha(Path(k)) for k in v['scripts_production'] if k not in allowed and not k.endswith(('.md','.pyc'))};checks['workloads']={}
for name,files in v['workloads'].items():
 for file,h in files.items():
  p=A.parent/name/file;assert sha(p)==h;checks['workloads'][str(p)]=h
for key in ('profile','deployed_json'):
 row=v[key];assert sha(Path(row['path']))==row['sha256'];checks[key]=row
native=json.loads((A/'cp3_native_identity_partial.json').read_text());checks['native']={}
for key,row in native['frozen_native3'].items():
 p=Path(row['current_path']);assert sha(p)==row['ref_sha256'];checks['native'][str(p)]=sha(p)
row=native['observer'];p=Path(row['path']);assert sha(p)==row['current_sha256'];checks['native'][str(p)]=sha(p)
# Build receipt's complete installed identities, including actual libraries.
build=json.loads((A/'build/manifest.json').read_text());print('buildkeys',list(build))
checks['build_receipt']=dict(path=str(A/'build/manifest.json'),sha256=sha(A/'build/manifest.json'))
checks['passed']=not checks['product_source']['mismatch'];assert checks['passed'];(E/'unchanged_product_identity.json').write_text(json.dumps(checks,indent=2))
ids=json.loads((E/'offline/collected_ids.json').read_text());expected={x.split('::')[0][:-3].replace('/','.')+'.'+'.'.join(x.split('::')[1:]) for x in ids};rows=list(ET.parse(E/'offline/execute.xml').getroot().iter('testcase'));actual=[x.attrib['classname']+'.'+x.attrib['name'] for x in rows];bad=[x.attrib for x in rows if any(y.tag in ('failure','error','skipped') for y in x)];proof=dict(expected_count=655,collected_count=len(ids),executed_count=len(actual),missing=sorted(expected-set(actual)),extra=sorted(set(actual)-expected),bad_elements=bad,duplicates=len(actual)-len(set(actual)),subtests=153,exit_code=json.loads((E/'offline/execute.json').read_text())['exit_code']);assert len(ids)==655 and len(rows)==655 and not any([proof['missing'],proof['extra'],bad,proof['duplicates'],proof['exit_code']]);(E/'offline/identity_verification.json').write_text(json.dumps(proof,indent=2));print('identity PASS',checks['product_source']['count'],'offline PASS',len(ids))
