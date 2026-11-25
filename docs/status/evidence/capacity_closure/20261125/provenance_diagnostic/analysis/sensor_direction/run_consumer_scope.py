"""Execute the prospectively fixed four-view and one-row matrix."""
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import time
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'consumer_scope01'
cases=[]
for label,source in [('current',ROOT/'projection_control01/plane/world.sdf'),
                     ('old',ROOT/'projection_control01/old_plane/world.sdf')]:
    for sign in (-1,1):
        tree=ET.parse(source)
        node=tree.find("world/model[@name='sensor']/pose")
        pose=list(map(float,node.text.split()));pose[4]+=sign*math.radians(5)
        node.text=' '.join(format(x,'.17g') for x in pose)
        name=label+('_minus5' if sign<0 else '_plus5')
        path=OUT/(name+'.sdf');tree.write(path,encoding='utf-8',xml_declaration=True)
        cases.append(dict(name=name,world=str(path),shape='normal'))
tree=ET.parse(ROOT/'projection_control01/plane/world.sdf')
vertical=tree.find("world/model[@name='sensor']/link/sensor/lidar/scan/vertical")
for name,value in [('samples','1'),('min_angle','0'),('max_angle','0')]:vertical.find(name).text=value
path=OUT/'one_row.sdf';tree.write(path,encoding='utf-8',xml_declaration=True)
cases.append(dict(name='one_row',world=str(path),shape='one_row'))
commands=[]
for mode in ('nearest','candidate'):
    resources=OUT/(mode+'_resources')
    old='nearest' if mode=='nearest' else 'interpolated'
    shutil.copytree(ROOT/'projection_ab01'/(old+'_resources'),resources)
    shader,=resources.rglob('gpu_rays_2nd_pass_fs.glsl')
    text=shader.read_text().replace('vec4 nearest = texture2D(source, uv);',
        'vec4 nearest = texture2D(source, uv);\n  if (texSize.x < 3.0 || texSize.y < 3.0) return nearest;')
    shader.write_text(text)
    for case in cases:
        command=json.loads((ROOT/'projection_control01/plane_command.json').read_text())
        command[2]='IGN_RENDERING_RESOURCE_PATH='+str(resources)
        command[command.index('--world')+1]=case['world']
        label=mode+'_'+case['name']
        command[command.index('--out')+1]=str(OUT/label)
        paths=[Path(__file__),ROOT/'run_native_sequence.py',OUT/'PLAN.md',Path(case['world']),shader]
        hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
        (OUT/(label+'_freeze.json')).write_text(json.dumps(hashes,indent=2)+'\n')
        (OUT/(label+'_command.json')).write_text(json.dumps(command,indent=2)+'\n')
        commands.append((label,command,hashes,resources))
(OUT/'cases.json').write_text(json.dumps(cases,indent=2)+'\n')
started=time.monotonic()
for label,command,hashes,resources in commands:
    if time.monotonic()-started>1655:raise RuntimeError('MATRIX_WALL_BUDGET')
    with (OUT/(label+'.log')).open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
    ogre=(Path.home()/'.ignition/rendering/ogre.log').read_text()
    (OUT/(label+'_ogre.log')).write_text(ogre)
    assert str(resources/'ogre/media/materials/programs') in ogre
    print(label,result.returncode,flush=True)
    assert result.returncode==0
    assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
(OUT/'execution.json').write_text(json.dumps(dict(worlds=len(commands),elapsed_s=time.monotonic()-started,scored_units=0),indent=2)+'\n')
