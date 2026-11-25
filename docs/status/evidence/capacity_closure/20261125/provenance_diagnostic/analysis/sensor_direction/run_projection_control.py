"""Preserve all first/steady frames for the projection intervention."""
import hashlib
import json
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parent
OUTPUT=ROOT/'projection_control01'
RENDERER=Path('/home/adamliao/.cache/elfin-rendering-projection-20261126/install')
worlds=[('plane','combined_plane'),('raised','combined_raised'),
        ('old_plane','combined_old_plane'),('old_raised','combined_old_raised'),
        ('aligned_baseline','rebuilt_original'),('aligned_raised','combined_raised')]
(OUTPUT/'execution_addendum.json').write_text(json.dumps(dict(
    cases=worlds,attempts=6,scored_units=0,
    explanation='five candidate worlds plus one not-yet-captured aligned baseline, frozen before launch; three frames each',
    capture_s=90,cleanup_s=40),indent=2))
for label,prior in worlds:
    command=json.loads((ROOT/'native01'/(prior+'_command.json')).read_text())
    command[4]=str(ROOT/'run_native_sequence.py')
    command[command.index('--out')+1]=str(OUTPUT/label)
    if label.startswith('aligned_'):
        command[command.index('--world')+1]=str(ROOT.parent/'interior_control/world.sdf')
    files=[Path(__file__),ROOT/'run_native_sequence.py',OUTPUT/'plan.json',OUTPUT/'execution_addendum.json',
           Path(command[command.index('--world')+1])]
    if label!='aligned_baseline':
        links=OUTPUT/(label+'_libraries');links.mkdir(exist_ok=False)
        sensor=ROOT/'indexed/libignition-sensors6-gpu_lidar.so.6.9.0'
        core=RENDERER/'lib/libignition-rendering6.so.6.6.4'
        plugin=RENDERER/'lib/libignition-rendering6-ogre.so.6.6.4'
        for path,alias in [(sensor,'libignition-sensors6-gpu_lidar.so.6'),(core,'libignition-rendering6.so.6'),(plugin,'libignition-rendering6-ogre.so.6')]:
            (links/alias).symlink_to(path.resolve())
        command[2]='IGN_RENDERING_RESOURCE_PATH='+str(RENDERER/'share/ignition/ignition-rendering6')
        for arg,value in [('--plugin-path',RENDERER/'lib'),('--library-path',links),
                          ('--expected-renderer-sha',hashlib.sha256(plugin.read_bytes()).hexdigest())]:
            command[command.index(arg)+1]=str(value)
        files += [sensor,core,plugin,*list((RENDERER/'share').rglob('gpu_rays*glsl'))]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (OUTPUT/(label+'_freeze.json')).write_text(json.dumps(hashes,indent=2))
    (OUTPUT/(label+'_command.json')).write_text(json.dumps(command,indent=2))
    with (OUTPUT/(label+'.log')).open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
    ogre=(Path.home()/'.ignition/rendering/ogre.log').read_text()
    (OUTPUT/(label+'_ogre.log')).write_text(ogre)
    print(label,result.returncode,flush=True)
    assert result.returncode==0
    assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
