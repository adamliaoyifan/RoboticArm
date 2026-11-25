"""Exercise actual colcon-installed pair and publisher, without manual links."""
import hashlib
import json
from pathlib import Path
import subprocess
import time

ROOT=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction')
OUT=Path(__file__).resolve().parent/'native';OUT.mkdir()
install=Path('/home/adamliao/.cache/elfin-capacity-certreserve-20261126/install-production')
renderer=install/'ignition_rendering_vendor/opt/ignition-rendering6'
sensor=install/'ignition_sensors_vendor/lib'
plugin=renderer/'lib/ign-rendering-6/engine-plugins/libignition-rendering6-ogre.so'
cases={case:ROOT/'projection_control01'/case for case in ('plane','aligned_raised')}
cases['one_row']=ROOT/'consumer_scope01/candidate_one_row'
plan=dict(scored_units=0,cases={n:str(p) for n,p in cases.items()},frames_per_case=3,
    capture_s=90,cleanup_s=40,wall_s=750,
    gates='mapped three-library identity; XYZ bit-parity with qualified prototype; finite masks equal; native output intensity zero; zero residuals',
    scope='installed packaging parity and physical-obstacle controls; no capacity/hardware/global-range claim')
(OUT/'plan.json').write_text(json.dumps(plan,indent=2)+'\n')
started=time.monotonic()
for case,prior in cases.items():
    command=json.loads((ROOT/'projection_control01/plane_command.json').read_text())
    command[0]='/home/adamliao/.cache/elfin-capacity-certreserve-20261126/scripts/production/run.sh'
    command[2]='IGN_RENDERING_RESOURCE_PATH='+str(renderer/'share/ignition/ignition-rendering6')
    command.insert(3,'LD_LIBRARY_PATH='+str(renderer/'lib'))
    for arg,value in [('--world',prior/'world.sdf'),('--out',OUT/case),
        ('--plugin-path',plugin.parent),('--library-path',sensor),
        ('--expected-renderer-sha',hashlib.sha256(plugin.read_bytes()).hexdigest()),
        ('--expected-sensor-sha',hashlib.sha256((sensor/'libignition-sensors6-gpu_lidar.so').read_bytes()).hexdigest())]:
        command[command.index(arg)+1]=str(value)
    paths=[Path(__file__),ROOT/'run_native_sequence.py',OUT/'plan.json',prior/'world.sdf',plugin,
        renderer/'lib/libignition-rendering6.so',sensor/'libignition-sensors6-gpu_lidar.so']
    paths+=list((renderer/'share').rglob('gpu_rays*glsl'))
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    (OUT/(case+'_freeze.json')).write_text(json.dumps(hashes,indent=2)+'\n')
    (OUT/(case+'_command.json')).write_text(json.dumps(command,indent=2)+'\n')
    with (OUT/(case+'.log')).open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
    print(case,result.returncode,flush=True)
    assert result.returncode==0
    assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
(OUT/'execution.json').write_text(json.dumps(dict(cases=3,elapsed_s=time.monotonic()-started),indent=2)+'\n')
