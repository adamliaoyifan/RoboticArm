"""Prospective positive fixture: the bound ray hits the center of a 3cm top face."""
import hashlib,json,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
r=Path(__file__).resolve().parent
p=json.loads((r/'native_plane/plan.json').read_text());origin=np.array(p['source']['translation'])
direction=np.array(p['source']['source_xyz']);direction=np.asarray(p['source']['rotation']).reshape(3,3)@(direction/np.linalg.norm(direction))
floor=p['visual_floor_z_container'];distance=(floor+.03-origin[2])/direction[2]
assert distance>0
hit=origin+direction*distance
root=r/'interior_control';root.mkdir(exist_ok=False)
tree=ET.parse(r/'native_plane/raised.sdf')
tree.find("world/model[@name='raised']/pose").text=' '.join(map(str,[hit[0],hit[1],floor+.015,0,0,0]))
world=root/'world.sdf';tree.write(world,encoding='utf-8',xml_declaration=True)
plan=dict(schema='native-ray-interior-control-v1',scored_units=0,attempts_per_artifact=1,
 purpose='previous fixture has zero central top-face rays; this is new coverage, not a retry or old-verdict replacement',
 source_ray_index=7028,expected_top_xyz=hit.tolist(),floor_z=floor,
 expected=dict(minimum_samples=1,selected_ray_top_error_max_m=.001,range_error_increase_max_m=.00002,no_return_mask_equal=True),
 workload='same static sensor, original baseline and v2 candidate, one world each,90s capture +40s cleanup',
 world_sha256=hashlib.sha256(world.read_bytes()).hexdigest(),source_plan_sha256=hashlib.sha256((r/'native_plane/plan.json').read_bytes()).hexdigest())
(root/'plan.json').write_text(json.dumps(plan,indent=2))
