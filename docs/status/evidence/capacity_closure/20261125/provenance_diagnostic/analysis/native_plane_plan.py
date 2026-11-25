"""Freeze two native source controls using an observed settled pose, no packing."""
from pathlib import Path
import json,hashlib,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
r=Path(__file__).resolve().parent
source=r/'previous_six_hits.json';rows=json.loads(source.read_text())
point=next(row for row in rows if row['input_stamp_ns']==48900000000)
mesh=json.loads((r/'mesh_floor.json').read_text())
visual=next(m for m in mesh['meshes'] if Path(m['path']).name=='container_visual.stl')
floor=visual['rows'][rows.index(point)]['nearest_surface_z']
base=r.parents[1]/'g3_failure_review/lidar_plane_controls/plane/world.sdf'
root=r/'native_plane';root.mkdir(exist_ok=False)
for variant in ('plane','raised'):
 tree=ET.parse(base);world=tree.getroot().find('world')
 world.find("model[@name='floor']/pose").text=f'0 0 {floor:.17g} 0 0 0'
 rpy=Rotation.from_matrix(np.asarray(point['rotation']).reshape(3,3)).as_euler('xyz')
 world.find("model[@name='sensor']/pose").text=' '.join(format(v,'.17g') for v in [*point['translation'],*rpy])
 if variant=='raised':
  xyz=point['container_xyz']
  model=ET.SubElement(world,'model',name='raised');ET.SubElement(model,'static').text='true'
  ET.SubElement(model,'pose').text=f'{xyz[0]} {xyz[1]} {floor+.015} 0 0 0'
  link=ET.SubElement(model,'link',name='body');v=ET.SubElement(link,'visual',name='obstacle')
  geom=ET.SubElement(v,'geometry');box=ET.SubElement(geom,'box');ET.SubElement(box,'size').text='.2 .2 .03'
 path=root/(variant+'.sdf');tree.write(path,encoding='utf-8',xml_declaration=True)
plan=dict(scope='non-scored native source controls; two isolated static worlds,90s capture each plus40s cleanup; no product/capacity units',
 sample_index=point['source_index'],source=point,visual_floor_z_container=floor,
 inputs={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (source,r/'mesh_floor.json',base)},
 expectations=['paired installed renderer identity,zero residuals','compare indexed plane point to live input,20um comparison bound inherited from existing ray invariance control; do not tune after results',
 'measure all ROI plane residuals vs known flat surface','raised box remains distinguishable3cm above floor; retain actual hits,do not waive obstacle controls'],
 worlds={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in root.glob('*.sdf')})
(root/'plan.json').write_text(json.dumps(plan,indent=2))
