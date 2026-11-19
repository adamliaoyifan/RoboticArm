import json,subprocess,time,xml.etree.ElementTree as ET
from pathlib import Path
root=Path(__file__).parent
files=json.loads(Path('docs/status/evidence/final_qualification/20261119/window_repair/offline_final/test_files.json').read_text())
files+=['src/luggage_planning/test/'+name for name in ('test_joint_operation_candidates.py','test_joint_operation_planner.py','test_joint_operation_scenes.py','test_joint_operation_contact_search.py','test_admission_replay.py','test_placement_frontier.py','test_early_candidate_admission.py','test_search_schedule.py','test_preparation_profile.py','test_preparation_refresh.py','test_placement_entry_matrix.py','test_placement_batches.py','test_preparation_map_inputs.py')]
files+=['src/luggage_planning/test/test_candidate_binding_context.py','src/luggage_planning/test/test_frontier_cursor.py','src/luggage_planning/test/test_preparation_contact_opportunities.py']
files+=['scripts/production/test_timing_measurements.py','scripts/production/test_packing_search_report.py']
(root/'test_files.json').write_text(json.dumps(files,indent=2)+'\n')
for label,extra in [('collect',['--collect-only','-q']),('execute',['-q','--junitxml',str(root/'execute.xml')])]:
 cmd=['scripts/production/run.sh','python3','scripts/production/test_source.py']+extra+files
 start=time.monotonic()
 with (root/(label+'.log')).open('w') as log:r=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
 (root/(label+'.json')).write_text(json.dumps(dict(argv=cmd,exit_code=r.returncode,elapsed_s=time.monotonic()-start),indent=2)+'\n')
 print(label,r.returncode,flush=True)
 if r.returncode:raise SystemExit(r.returncode)
elements=list(ET.parse(root/'execute.xml').getroot().iter('testcase'))
ids=[r.strip() for r in (root/'collect.log').read_text().splitlines() if '::' in r and not r.startswith(' ')]
bad=[e.attrib for e in elements if any(c.tag in ('failure','error','skipped') for c in e)]
(root/'collected_ids.json').write_text(json.dumps(ids,indent=2)+'\n')
subprocess.run(['python3',str(root/'check_identity.py')],check=True)
