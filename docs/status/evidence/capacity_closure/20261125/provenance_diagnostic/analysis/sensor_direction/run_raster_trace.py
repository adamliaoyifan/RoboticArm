"""Two bounded native readbacks, exact unchanged-output control."""
import hashlib
import json
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'raster_trace01'
INSTALL=Path('/home/adamliao/.cache/elfin-rendering-raster-trace-20261126/install')
sensor=ROOT/'indexed/libignition-sensors6-gpu_lidar.so.6.9.0'
libraries=OUT/'libraries';libraries.mkdir()
for name,source in [
    ('libignition-rendering6.so.6',INSTALL/'lib/libignition-rendering6.so.6'),
    ('libignition-rendering6-ogre.so.6',INSTALL/'lib/libignition-rendering6-ogre.so.6'),
    ('libignition-sensors6-gpu_lidar.so.6',sensor)]:
    (libraries/name).symlink_to(source.resolve())
renderer_sha=hashlib.sha256((INSTALL/'lib/libignition-rendering6-ogre.so.6').read_bytes()).hexdigest()
for case in ('plane','old_plane'):
    trace=OUT/(case+'_textures');trace.mkdir()
    command=json.loads((ROOT/'projection_control01'/(case+'_command.json')).read_text())
    command[2]='IGN_RENDERING_RESOURCE_PATH='+str(INSTALL/'share/ignition/ignition-rendering6')
    command.insert(3,'ELFIN_RENDERER_TRACE_DIR='+str(trace))
    command[command.index('--out')+1]=str(OUT/case)
    command[command.index('--plugin-path')+1]=str(INSTALL/'lib')
    command[command.index('--library-path')+1]=str(libraries)
    command[command.index('--expected-renderer-sha')+1]=renderer_sha
    paths=[Path(__file__),ROOT/'run_native_sequence.py',OUT/'plan.json',
        INSTALL/'lib/libignition-rendering6-ogre.so.6',INSTALL/'lib/libignition-rendering6.so.6',sensor,
        Path(command[command.index('--world')+1])]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    (OUT/(case+'_freeze.json')).write_text(json.dumps(hashes,indent=2)+'\n')
    (OUT/(case+'_command.json')).write_text(json.dumps(command,indent=2)+'\n')
    with (OUT/(case+'.log')).open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
    print(case,result.returncode,flush=True)
    assert result.returncode==0
    assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
    assert len(list(trace.glob('*.rgb32f')))==3
    for p in trace.glob('*.json'):
        metadata=json.loads(p.read_text())
        assert p.with_suffix('.rgb32f').stat().st_size==metadata['width']*metadata['height']*12
