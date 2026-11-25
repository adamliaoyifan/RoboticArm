"""Compare first and later frames after hiding the internal canvas initially."""
import hashlib
import json
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parent
OUTPUT=ROOT/'canvas_installed01'
OUTPUT.mkdir(exist_ok=False)
(OUTPUT/'plan.json').write_bytes((ROOT/'canvas_control01/plan.json').read_bytes())
RENDERER=Path('/home/adamliao/.cache/elfin-rendering-canvas-colcon-20261126/install/ignition_rendering_vendor/opt/ignition-rendering6')
for label,previous in [('plane','original_plane'),('old_plane','original_old_plane')]:
    command=json.loads((ROOT/'frame_sequence01'/(previous+'_command.json')).read_text())
    links=OUTPUT/(label+'_libraries');links.mkdir(exist_ok=False)
    sensor=ROOT/'original/libignition-sensors6-gpu_lidar.so.6.9.0'
    core=RENDERER/'lib/libignition-rendering6.so.6.6.4'
    plugin=RENDERER/'lib/libignition-rendering6-ogre.so.6.6.4'
    for path,alias in [(sensor,'libignition-sensors6-gpu_lidar.so.6'),(core,'libignition-rendering6.so.6'),(plugin,'libignition-rendering6-ogre.so.6')]:
        (links/alias).symlink_to(path.resolve())
    command[2]='IGN_RENDERING_RESOURCE_PATH='+str(RENDERER/'share/ignition/ignition-rendering6')
    for arg,value in [('--out',OUTPUT/label),('--plugin-path',RENDERER/'lib'),('--library-path',links),
                      ('--expected-renderer-sha',hashlib.sha256(plugin.read_bytes()).hexdigest())]:
        command[command.index(arg)+1]=str(value)
    files=[ROOT/'canvas_control01/colcon_result.json',ROOT/'canvas_control01/colcon_source_identity.json',sensor,core,plugin,Path(__file__),ROOT/'run_native_sequence.py',OUTPUT/'plan.json',Path(command[command.index('--world')+1])]
    files+=list((RENDERER/'share').rglob('gpu_rays*glsl'))
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (OUTPUT/(label+'_freeze.json')).write_text(json.dumps(hashes,indent=2))
    (OUTPUT/(label+'_command.json')).write_text(json.dumps(command,indent=2))
    with (OUTPUT/(label+'.log')).open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
    ogre=(Path.home()/'.ignition/rendering/ogre.log').read_text()
    (OUTPUT/(label+'_ogre.log')).write_text(ogre)
    assert str(RENDERER/'share/ignition/ignition-rendering6/ogre/media/materials/programs') in ogre
    print(label,result.returncode,flush=True)
    assert result.returncode==0
    assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
