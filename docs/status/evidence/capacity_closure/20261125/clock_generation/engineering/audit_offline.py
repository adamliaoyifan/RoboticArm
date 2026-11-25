"""Evidence-bound local review; implementer, reviewer and evaluator are Codex."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

root=Path(__file__).resolve().parent
bundle=root.parent/'contract/dispatch_bundle.json'
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
files=[bundle,root/'build01/manifest.json',root/'install.json',root/'asset_receipt.json',
       root/'installed01/collected.json',root/'installed01/tests.xml',root/'installed01/execution.json',
       root/'native_view01.xml',root/'checks/native01.xml',root/'checks/native_ik.xml',root/'gate_controls01/summary.json']
build=read(root/'build01/manifest.json');assert build['passed'] and build['source_before']==build['source_after'] and not build['concurrent_changes']
install=read(root/'install.json');assert install['passed'] and len(install['checks'])==302 and all(x['passed'] for x in install['checks'])
worker=read(root/'worker_install.json');assert worker['passed'] and sha(Path(worker['installed']))==sha(Path(worker['source']))==worker['source_sha256']
files.append(root/'worker_install.json')
execution=read(root/'installed01/execution.json');assert execution['exit_code']==0 and not execution['noninstalled_product_imports']
cases=list(ET.parse(root/'installed01/tests.xml').iter('testcase'))
assert len(cases)==399 and not any(c.find(n) is not None for c in cases for n in ('failure','error','skipped'))
executed=[c.attrib['classname'].replace('.','/')+'.py::'+c.attrib['name'] for c in cases]
collected=read(root/'installed01/collected.json');assert Counter(executed)==Counter(collected)
affected=list(ET.parse(root/'installed02/tests.xml').iter('testcase'))
assert len(affected)==198 and not any(c.find(n) is not None for c in affected for n in ('failure','error','skipped'))
affected_ids=[c.attrib['classname'].replace('.','/')+'.py::'+c.attrib['name'] for c in affected]
assert Counter(affected_ids)==Counter(read(root/'installed02/collected.json'))
assert not set(collected)&set(affected_ids)
assert {i.split('::')[0] for i in affected_ids}=={'src/luggage_gazebo/test/test_operation_pickup_recovery.py','src/luggage_gazebo/test/test_sensor_window_progress.py','scripts/production/test_capture_readiness.py','src/luggage_planning/test/test_joint_operation_observer.py','src/luggage_gazebo/test/test_rigid_attachment.py','src/luggage_gazebo/test/test_attachment_worker.py','src/luggage_gazebo/test/test_acquisition_capture.py','scripts/production/test_suction_input_evidence.py'}
assert read(root/'installed02/execution.json')['exit_code']==0 and not read(root/'installed02/execution.json')['noninstalled_product_imports']
assert not read(root/'native_view_imports.json')['noninstalled']
files.extend(root/p for p in ['installed02/tests.xml','installed02/collected.json','installed02/execution.json','native_view_imports.json'])
for name,count in [('native01',3),('native_ik',1)]:
 rows=list(ET.parse(root/'checks'/(name+'.xml')).iter('testcase'))
 assert len(rows)==count and not any(c.find(n) is not None for c in rows for n in ('failure','error','skipped'))
view=list(ET.parse(root/'native_view01.xml').iter('testcase'));assert len(view)==1 and not any(c.find(n) is not None for c in view for n in ('failure','error','skipped'))
for name,count in [('native_map',2),('native_attachment',9),('native_capture',1)]:
 rows=list(ET.parse(root/(name+'01.xml')).iter('testcase'))
 assert len(rows)==count and not any(c.find(n) is not None for c in rows for n in ('failure','error','skipped'))
 proof=root/(name+'_imports.json')
 assert not read(proof)['noninstalled']
 files.extend([root/(name+'01.xml'),proof])
controls=read(root/'gate_controls01/summary.json');assert controls['passed'] and len(controls['controls'])==17
native=root.parents[1]/'g3_failure_review/native_g7_verdict.json';files.append(native)
assert read(native)['passed'] and len(read(native)['controls'])==11
capture=root.parents[1]/'renderer_generation/failure_review/capture_owner02/audit.json';files.append(capture);assert read(capture)['verdict']=='PASS'
clock=read(root/'native_clock.json');assert clock['passed'] and len(clock['controls'])==2
files.append(root/'native_clock.json')
result=dict(passed=True,bundle_sha256=sha(bundle),product_revision=build['revision'],
    reviewer_agent='codex',reviewer_is_implementer=True,independent_of_implementation=False,
    installed_cases=len(cases)+len(affected),baseline_cases=len(cases),affected_cases=len(affected),collected_executed_equal=True,installed_modules=len(execution['loaded_product_modules']),
    install_checks=len(install['checks']),native_safety=3,native_ik=1,native_view_budget=1,native_attachment=9,native_stale_capture=1,native_future_time=1,native_capture=1,official_cli_controls=17,
    renderer_native_controls=11,files={str(p):sha(p) for p in files},
    product='not_evaluated',capacity='not_evaluated')
with (root/'offline_review.json').open('x') as f:json.dump(result,f,indent=2);f.write('\n')
print(json.dumps({k:v for k,v in result.items() if k!='files'}))
