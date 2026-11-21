#!/usr/bin/env python3
"""Declare real-CLI completeness/input controls for the finite-domain tool.

These controls test audit status/exit rules. Acceptance of the healthy pose and
geometric negative rules are independently checked by the replay control matrix.
"""
import json
from pathlib import Path

from luggage_planning.joint_operation.admission_replay import read_object

root=Path(__file__).resolve().parent
folder=root/'audit_cli_control_inputs';folder.mkdir(exist_ok=False)
execution=json.loads((root/'admission_controls_installed/healthy/execution.json').read_text())
argv=execution['argv']
store=Path(argv[argv.index('--store')+1]).resolve()
sha=argv[argv.index('--sha256')+1]
record=read_object(store,sha)
base=dict(schema='measured_admission_domain_v1',snapshot_sha256=record['snapshot_sha256'],
          binding_records=[sha])
for name,points in [('healthy',[[0.,0.]]),('duplicate',[[0.,0.],[0.,0.]]),('non_numeric',[['0',0.]])]:
    (folder/(name+'.json')).write_text(json.dumps(dict(base,points_xy=points)))
repo=Path.cwd()
tracked=[repo/path for path in ('scripts/production/audit_placement_admission.py',
    'src/luggage_planning/luggage_planning/joint_operation/admission_audit.py',
    'src/luggage_planning/luggage_planning/joint_operation/admission_replay.py',
    'src/luggage_packing/luggage_packing/selected_pose_admission.py')]
config=dict(schema='gate-controls-v1',cwd=str(repo),timeout_s=30,
    command=[str(repo/'scripts/production/run.sh'),'/usr/bin/python3',
        str(repo/'scripts/production/audit_placement_admission.py'),
        '--store',str(store),'--domain','{input}','--output','{input}.audit','--max-calls','1'],
    tracked_files=[str(path) for path in tracked],verdict_pointer='/status',reason_pointer='/error',
    cases=[dict(id='healthy',kind='healthy',input='healthy.json',expect=dict(exit_code=0,verdict='pass')),
        dict(id='duplicate',kind='negative',input='duplicate.json',
             expect=dict(exit_code=2,verdict='fail',reason_contains='DUPLICATE_EXACT_DOMAIN_POINT')),
        dict(id='non_numeric',kind='negative',input='non_numeric.json',
             expect=dict(exit_code=2,verdict='fail',reason_contains='FINITE_XY_PAIR_REQUIRED'))])
(folder/'matrix.json').write_text(json.dumps(config,indent=2)+'\n')
print(json.dumps(dict(matrix=str(folder/'matrix.json'),cases=3)))
