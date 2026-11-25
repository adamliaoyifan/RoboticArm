"""Save first and successive frames; never discard a startup failure."""
import hashlib
import json
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parent
OUTPUT=ROOT/'frame_sequence01'
OUTPUT.mkdir(exist_ok=False)
plan=dict(scored_units=0, attempts=4, frames_per_world=3,
    capture_s=90, cleanup_s=40,
    hypothesis='visible second-pass canvas contaminates first frame only',
    controls=['original renderer at both archived poses', 'v2 renderer at both poses'],
    expected='compare every frame against finite plane, preserve violations and every frame hash',
    boundary='not a corrected product; no changed gates or discarded first frames')
(OUTPUT/'plan.json').write_text(json.dumps(plan,indent=2))
for label, prior in [('original_plane','rebuilt_original'),('candidate_plane','combined_plane'),
                     ('original_old_plane','rebuilt_original'),('candidate_old_plane','combined_old_plane')]:
    command=json.loads((ROOT/'native01'/(prior+'_command.json')).read_text())
    command[4]=str(ROOT/'run_native_sequence.py')
    command[command.index('--out')+1]=str(OUTPUT/label)
    if label=='original_old_plane':
        command[command.index('--world')+1]=str(ROOT.parent.parents[1]/'g3_failure_review/native_g7/patched_plane/world.sdf')
    files=[Path(command[4]),Path(command[command.index('--world')+1]),Path(__file__),OUTPUT/'plan.json']
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (OUTPUT/(label+'_freeze.json')).write_text(json.dumps(hashes,indent=2))
    (OUTPUT/(label+'_command.json')).write_text(json.dumps(command,indent=2))
    with (OUTPUT/(label+'.log')).open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
    print(label,result.returncode,flush=True)
    assert result.returncode==0
    assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
