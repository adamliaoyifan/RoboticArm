from pathlib import Path
import subprocess,json,os
ROOT=Path(__file__).resolve().parents[6]
OUT=Path(__file__).resolve().parent
old=json.loads((ROOT/'docs/status/evidence/acceptance_prerequisite_repair/20261118/cp2_expected_final.json').read_text())
files=old['test_files']+['src/luggage_gazebo/test/'+name for name in (
 'test_rigid_attachment.py','test_native_attachment_controls.py','test_entity_replacement.py',
 'test_spawner_sync_measured.py','test_simulation_release.py','test_pf_r5a_fix1_spawn_fail_closed.py',
 'test_pf_r10_place_verify.py')]
base=['scripts/production/run.sh','env','OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','MKL_NUM_THREADS=1',
      'python3','scripts/production/test_source.py']
collect=base+['--collect-only','-q',*files,'-o','cache_dir='+str(OUT/'collect-cache')]
r=subprocess.run(collect,cwd=ROOT,capture_output=True,text=True)
(OUT/'cp2_collect.log').write_text(r.stdout+r.stderr)
if r.returncode:raise SystemExit(r.returncode)
ids=sorted(line for line in r.stdout.splitlines() if '::' in line and line.startswith(('src/','scripts/')))
assert len(ids)==len(set(ids)) and set(old['parent_ids']).issubset(ids)
expected=dict(scope='GEN4 fixed CP2 identities: original 455 plus affected attachment/spawner tests',
              test_files=files,expected_count=len(ids),parent_ids=ids,command=collect,
              original_count=455,added_ids=sorted(set(ids)-set(old['parent_ids'])))
(OUT/'cp2_expected_final.json').write_text(json.dumps(expected,indent=2))
run=base+['-q',*files,'--basetemp='+str(OUT/'cp2_cases'),'--junitxml='+str(OUT/'cp2.xml'),
          '-o','cache_dir='+str(OUT/'pytest-cache')]
(OUT/'cp2_command.json').write_text(json.dumps(run,indent=2))
with (OUT/'cp2.log').open('w') as log:
 result=subprocess.run(run,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
print(json.dumps(dict(expected_count=len(ids),added_count=len(expected['added_ids']),exit_code=result.returncode)))
raise SystemExit(result.returncode)
