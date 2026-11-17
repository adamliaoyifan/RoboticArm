"""Check retirement evidence and record finite coverage without renewing old proofs."""
import ast
from collections import Counter
import hashlib
import json
import platform
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

root=Path(__file__).resolve().parents[5]
evidence=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def xml_rows(name):
    rows=[]
    for case in ET.parse(evidence/(name+'.junit.xml')).getroot().iter('testcase'):
        state=next((s for s in ('failure','error','skipped') if case.find(s) is not None),'passed')
        rows.append(dict(id=case.get('classname')+'::'+case.get('name'),state=state,seconds=float(case.get('time','0'))))
    return rows
before=xml_rows('baseline_tests_offline'); after=xml_rows('after_tests_offline')
assert len(before)==len(after)==158
assert Counter(r['id'] for r in before)==Counter(r['id'] for r in after)
assert all(r['state']=='passed' for r in before+after)
deployment=xml_rows('after_deployment_cli');installed=xml_rows('installed_behavior')
assert len(deployment)==14 and len(installed)==24
assert all(r['state']=='passed' for r in deployment+installed)
archive=json.loads((root/'docs/archive/code/v1_wire_tools_20261118/manifest.json').read_text())
for row in archive['files']:
    assert sha(root/row['archive_path'])==row['sha256']==sha(evidence/'originals'/row['original_path'])
relative='src/luggage_planning/luggage_planning/place/place_service.py'
old=ast.parse((evidence/'originals'/relative).read_text())
new=ast.parse((root/relative).read_text())
retired={'_copy_segments','_build_motion_messages'}
old.body=[node for node in old.body if not isinstance(node,(ast.FunctionDef,ast.AsyncFunctionDef)) or node.name not in retired]
assert ast.dump(old,include_attributes=False)==ast.dump(new,include_attributes=False)
inputs=json.loads((evidence/'source_inputs_before.json').read_text())
drift=[]
for name,digest in inputs.items():
    current=sha(root/name) if (root/name).is_file() else None
    if current!=digest:drift.append(dict(path=name,before=digest,after=current))
assert {r['path'] for r in drift}=={
    'src/luggage_planning/luggage_planning/place/place_service.py',
    'src/luggage_planning/luggage_planning/joint_operation/aperture_tool_geometry.py',
    'src/luggage_planning/test/test_st09_typed_build.py'}
shared=root/'install-production'
shared_after={str(p.relative_to(shared)):sha(p) for p in sorted(shared.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}
shared_before=json.loads((evidence/'shared_install_before.json').read_text())
shared_drift=[name for name in shared_before.keys()|shared_after.keys() if shared_before.get(name)!=shared_after.get(name)]
assert not shared_drift,shared_drift
(evidence/'shared_install_after.json').write_text(json.dumps(shared_after,indent=2)+'\n')
private=json.loads((evidence/'private_paths.json').read_text());build=Path(private['work'])
for folder in ('build','build_v2'):
    for relative in ('CMakeCache.txt','CMakeFiles/CMakeOutput.log'):
        source=build/folder/relative
        if source.exists():
            dest=evidence/'cmake_records'/folder/relative;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(source,dest)
install=json.loads((evidence/'private_install_result.json').read_text())
assert install['passed'] and len(install['checks'])==261
result=dict(scope='offline cleanup; not a whole-chain execution acceptance',
    base_revision=json.loads((evidence/'baseline.json').read_text())['revision'],
    implementation_head_before_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),
    environment=dict(platform=platform.platform(),python=platform.python_version(),
      os_release=Path('/etc/os-release').read_text(),ros='humble',
      pytest_plugins='autoload disabled for pure offline unit tests after preserving launch_testing collection errors'),
    unchanged_existing_test_ids=True,before_tests=before,after_tests=after,
    after_deployment_cli=deployment,installed_behavior=installed,
    archive_hashes_match=True,remaining_place_service_ast_identical=True,
    source_inputs=len(inputs),source_drift=drift,
    shared_install_files=len(shared_after),shared_install_drift=shared_drift,
    private_install_checks=len(install['checks']),private_install_passed=True,
    private_paths=private,build_scope='fresh luggage_planning C++/ament install; unchanged dependencies copied with hashes',
    capture_complete=True,replay_possible=True,nodes_started=0,teardown='not_needed',
    not_evaluated=['whole-chain runtime/simulation/hardware execution', 'new frame geometric/runtime recertification',
                   'full native dependency rebuild', 'unknown external users outside this repository'])
(evidence/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({k:result[k] for k in ('unchanged_existing_test_ids','source_inputs','shared_install_files','shared_install_drift','private_install_checks','private_install_passed')}))
