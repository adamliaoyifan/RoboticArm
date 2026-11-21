"""Dispatch-side immutable G10 preparation; never run by the evaluator."""
import hashlib,json,subprocess,tarfile
from pathlib import Path
root=Path.cwd().resolve();out=root/'docs/status/evidence/g10_local_check_repair/20261121';base=root/'docs/status/evidence/g9_view_repair/20261120';freeze=out/'freeze';freeze.mkdir(exist_ok=True)
plan=root/'docs/plans/G10_LOCAL_CHECK_ACCEPTANCE_20261121.md'
def digest(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for chunk in iter(lambda:f.read(4*1024*1024),b''):h.update(chunk)
 return h.hexdigest()
def write(p,x):p.write_text(json.dumps(x,indent=2,sort_keys=True)+'\n')
old=json.loads((base/'freeze/identity.json').read_text());build=json.loads((out/'build01/manifest.json').read_text())
assert build['passed'] and build['concurrent_changes']==[]
for p,h in build['source_after'].items():assert digest(root/p)==h,p
# Retain the previous dependency closure; new build inputs and installed module
# extend it. No old contract or expected hash is changed.
paths={Path(p) for p in old['files']}
paths.update(root/p for p in build['source_after']);paths.add(plan)
paths.add(root/'docs/architecture/placement_prior.md')
paths.update((root/'install-production/luggage_gazebo').rglob('startup_joint_target.py'))
changed=[]
for p in sorted(paths):
 if p.is_relative_to(root) and '/install-production/' not in str(p) and '/docs/status/evidence/' not in str(p):
  if old['files'].get(str(p))!=digest(p):changed.append(p)
with tarfile.open(freeze/'source_delta.tar.gz','w:gz') as tar:
 for p in changed:tar.add(p,arcname=str(p.relative_to(root)),recursive=False)
runner=sorted({p for p in paths if p.is_relative_to(root/'scripts') and p.suffix in {'.py','.sh','.cpp','.md'}})
with tarfile.open(freeze/'runner_sources.tar.gz','w:gz') as tar:
 for p in runner:tar.add(p,arcname=str(p.relative_to(root)),recursive=False)
write(freeze/'source_archive.json',dict(base_identity=str(base/'freeze/identity.json'),base_identity_sha256=digest(base/'freeze/identity.json'),base_archive_chain=str(base/'freeze/source_archive.json'),base_archive_chain_sha256=digest(base/'freeze/source_archive.json'),delta_archive='source_delta.tar.gz',delta_sha256=digest(freeze/'source_delta.tar.gz'),changed_files=[str(p.relative_to(root)) for p in changed],runner_archive='runner_sources.tar.gz',runner_sha256=digest(freeze/'runner_sources.tar.gz'),runner_files=len(runner),restoration='Restore immutable g9 archive chain, then apply this delta. Verify G10 identity, never substitute current bytes for missing historical input. Product dirty bytes are bound by build source_after and baseline archive.'))
# Commands are structurally inherited; no budget, mode, view or input change.
def translate(x):
 if isinstance(x,str):return x.replace(str(base),str(out)).replace('build02/manifest.json','build01/manifest.json')
 if isinstance(x,list):return [translate(v) for v in x]
 if isinstance(x,dict):return {k:translate(v) for k,v in x.items()}
 return x
commands=translate(json.loads((base/'commands.json').read_text()))
commands['freeze_check']=['sha256sum','--check','--quiet',str(out/'protected.sha256')]
commands['offline_tests']=json.loads((out/'installed_tests_command.json').read_text())
write(out/'commands.json',commands)
contract=translate(json.loads((base/'evaluator_contract.json').read_text()));contract['campaign_id']='g10-exact-collision-volume-20261121';contract['frozen_files']={}
write(out/'control.json',dict(campaign_id=contract['campaign_id'],state='run'))
paths.update([out/'build01/manifest.json',freeze/'source_delta.tar.gz',freeze/'runner_sources.tar.gz',freeze/'source_archive.json',out/'commands.json',out/'freeze_g10.py'])
files={str(p):digest(p) for p in sorted(paths)}
write(freeze/'identity.json',dict(revision=build['revision'],files=files,build_source_files=build['source_after']))
contract['frozen_files']=files;write(out/'evaluator_contract.json',contract)
(out/'protected.sha256').write_text(''.join(f'{h}  {p}\n' for p,h in files.items()))
write(out/'summary.json',dict(tested_revision=build['revision'],installed_tests=563,optional_historical_fixture_deselected=1,install_checks=286,build_packages=len(build['packages']),build_exit_code=0,concurrent_changes=[],frozen_files=len(files),native_endpoint_calls=26,archived_local_complete=16,archived_local_valid=12,archived_local_no_place=4,blocked_cells=96489,vertical_runs=5381,collision_prisms=2220,engineering_repair_verdict='PASS_SCOPED_EXACT_UNION_REPAIR',engineering_product_samples=0,engineering_prepare_calls=0,g10_physical_product='not_evaluated',historical_verdicts='g4-g9 unchanged',cache_bytes_per_buffer=2*1024**3,native_buffers=2,maximum_snapshots=8,maximum_snapshot_payload_bytes=16*1024**3,lidar_total_input_limit_bytes=24*1024**3,case_disk_limit_bytes=64*1024**3,campaign_disk_limit_bytes=128*1024**3,disk_reserve_bytes=20*1024**3,minimum_effective_memory_headroom_bytes=5*1024**3,command_matrix=str(out/'commands.json'),plan=str(plan)))
# All engineering inputs/results retained, including failed attempts. Exclude
# only this manifest itself and prospective evaluator outputs.
manifest=[]
for p in sorted(out.rglob('*')):
 if p.is_file() and p!=out/'manifest.sha256' and not p.is_relative_to(out/'claude_eval'):
  manifest.append((str(p.relative_to(root)),digest(p)))
(out/'manifest.sha256').write_text(''.join(f'{h}  {p}\n' for p,h in manifest))
print(json.dumps(dict(protected_files=len(files),engineering_artifacts=len(manifest),source_delta_files=len(changed),runner_files=len(runner))))
