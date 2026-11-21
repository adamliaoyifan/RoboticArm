#!/usr/bin/env python3
"""Keep executable input bytes; recover prior build bytes only by exact hash."""
import hashlib
import json
from pathlib import Path
import subprocess

root=Path(__file__).resolve().parent
destination=root/'program_objects';destination.mkdir(exist_ok=True)
paths=list(root.glob('*.py'))+[Path(name) for name in (
    'scripts/production/audit_placement_admission.py',
    'src/luggage_planning/luggage_planning/joint_operation/admission_audit.py',
    'src/luggage_planning/luggage_planning/joint_operation/admission_replay.py',
    'src/luggage_planning/luggage_planning/joint_operation/placement_admission.py',
    'src/luggage_packing/luggage_packing/selected_pose_admission.py',
    'src/luggage_packing/luggage_packing/horizontal_contact_support.py',
    'src/luggage_planning/test/test_admission_shared_support.py',
    'src/luggage_planning/test/test_admission_audit.py',
    'src/uld_occ_observer/test/test_observation_cli.py',
    'src/uld_occ_observer/src/serialization.cpp',
    'src/uld_occ_observer/CMakeLists.txt',
    '/tmp/packing-admission-native-20261122/observer_cli',
)]
rows=[]
def preserve(raw,name,provenance):
    sha=hashlib.sha256(raw).hexdigest()
    path=destination/(sha+'-'+Path(name).name)
    if path.exists():assert path.read_bytes()==raw
    else:path.write_bytes(raw)
    rows.append(dict(source=name,sha256=sha,object=str(path.relative_to(root)),provenance=provenance))
for path in paths:preserve(path.read_bytes(),str(path),'current bytes captured before further edits')
for generation in ('production_build_01','production_build_02'):
    receipt=json.loads((root/generation/'manifest.json').read_text())
    for name in [str(path) for path in paths if str(path).startswith('src/')]:
        expected=receipt['source_after'].get(name)
        if not expected:continue
        raw=Path(name).read_bytes()
        if hashlib.sha256(raw).hexdigest()!=expected:
            captured=list(destination.glob(expected+'-*'))
            raw=(captured[0].read_bytes() if captured else
                 subprocess.check_output(['git','show',receipt['revision']+':'+name]))
        assert hashlib.sha256(raw).hexdigest()==expected,(generation,name)
        preserve(raw,name,'exact SHA-verified recovery for '+generation)
with (root/'program_captures.jsonl').open('a') as stream:
    for row in rows:stream.write(json.dumps(row)+'\n')
print(json.dumps(dict(captured_versions=len(rows),objects=len(list(destination.iterdir())))))
