"""Same-owner bounded diagnostic qualification, exact test IDs and installed imports."""
from collections import Counter
import hashlib,json
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
r=Path(__file__).resolve().parent
bundle=r.parent/'contract/dispatch_bundle.json'
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
files=[bundle,r/'build02/manifest.json',r/'install02.json',r/'asset_receipt.json',
       r/'installed01/collected.json',r/'installed01/tests.xml',r/'installed01/execution.json',
       r/'checks/native01.xml',r/'native_map02.xml',r/'native_map02_imports.json',
       r/'native_floor02/summary.yaml',r/'native_floor02/observations.yaml',r/'native_clock.json',r/'gate_controls01/summary.json']
b=read(r/'build02/manifest.json');assert b['passed'] and b['source_before']==b['source_after'] and not b['concurrent_changes']
i=read(r/'install02.json');assert i['passed'] and len(i['checks'])==302 and all(c['passed'] for c in i['checks'])
e=read(r/'installed01/execution.json');assert e['exit_code']==0 and not e['noninstalled_product_imports']
for path,count in [('installed01/tests.xml',424),('checks/native01.xml',3),('native_map02.xml',3)]:
 rows=list(ET.parse(r/path).iter('testcase'))
 assert len(rows)==count and not any(c.find(k) is not None for c in rows for k in ('failure','error','skipped')),(path,len(rows))
 if path.startswith('installed'):
  ids=[c.attrib['classname'].replace('.','/')+'.py::'+c.attrib['name'] for c in rows]
  assert Counter(ids)==Counter(read(r/'installed01/collected.json'))
assert not read(r/'native_map02_imports.json')['noninstalled']
f=yaml.safe_load((r/'native_floor02/summary.yaml').read_text());assert f['complete'] and f['endpoints']>=1
n=read(r/'native_clock.json');assert n['passed'] and len(n['controls'])==3
c=read(r/'gate_controls01/summary.json');assert c['passed'] and len(c['controls'])==17
assert read(r/'test_reuse.json')['passed']
files.append(r/'test_reuse.json')
result=dict(passed=True,bundle_sha256=sha(bundle),product_revision=b['revision'],
 reviewer_agent='codex',reviewer_is_implementer=True,independent_of_implementation=False,
 installed_tests=424,installed_modules=len(e['loaded_product_modules']),install_checks=302,
 native_safety=3,native_O=3,native_core=3,official_cli_controls=17,
 files={str(p):sha(p) for p in files},product='not_evaluated',capacity='not_evaluated')
with (r/'offline_review.json').open('x') as out:json.dump(result,out,indent=2)
print(json.dumps({k:v for k,v in result.items() if k!='files'}))
