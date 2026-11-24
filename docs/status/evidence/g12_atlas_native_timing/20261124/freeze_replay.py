"""Freeze qualified native replay inputs without granting any product/live run."""
from pathlib import Path
import hashlib,json,subprocess,xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[5]
base=Path(__file__).resolve().parent
old=root/'docs/status/evidence/g12_atlas_binding_repair/20261124'
build=json.loads((base/'build01/manifest.json').read_text())
assert build['passed'] and build['concurrent_changes']==[]
assert json.loads((base/'install01.json').read_text())['passed']
suite=ET.parse(base/'native_atlas01.xml')
assert sum(int(s.attrib.get('tests','0')) for s in suite.iter('testsuite'))==26
assert all(int(s.attrib.get(k,'0'))==0 for s in suite.iter('testsuite') for k in ('failures','errors','skipped'))
imports=json.loads((base/'native_atlas01_imports.json').read_text())['source_imports']
assert isinstance(imports,(dict,list)) and not imports
paths=[base/'PLAN.md',base/'run_carry_replay.py',base/'freeze_replay.py',base/'build01/manifest.json',base/'native_atlas01.xml',base/'native_atlas01_imports.json',base/'install01.json',
 old/'carry_replay_inputs.py',old/'carry_parity01.json',old/'carry_seed_inventory01.json',old/'carry_native01/summary.json',
 root/'docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/coverage1/runtime/robot.urdf',root/'docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/coverage1/runtime/robot.srdf',
 root/'docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/coverage1/runtime/prepare/boundaries.jsonl',root/'docs/status/evidence/g12_static_sync_repair/20261124/build01/manifest.json']
prefix=Path('/home/adamliao/.cache/elfin-g12-atlas-binding/install-production')
paths += [prefix/'luggage_planning/lib/luggage_planning'/name for name in ('grasp_local_check_node','snapshot_joint_path_node')]
record=dict(schema='native-replay-engineering-freeze-v1',plan_revision='af5823539de1466fa85a9d9e863e339c948a4ab8',product_revision=build['revision'],procedure_revision=subprocess.check_output(['git','-C',str(root),'rev-parse','HEAD'],text=True).strip(),
 files={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},native_ik_remaining_cap=1023,connection_cap=32,wall_s=296,scored_units=0,live_release=False)
with (base/'replay_freeze.json').open('x') as stream:json.dump(record,stream,indent=2)
print(json.dumps({k:v for k,v in record.items() if k!='files'}))
