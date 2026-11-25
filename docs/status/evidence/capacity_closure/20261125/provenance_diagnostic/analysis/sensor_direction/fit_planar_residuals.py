"""Diagnose per-camera residual shape; fits never alter sensor evidence."""
import importlib.util
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('measure',ROOT/'measure_frame_sequence.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
spec=importlib.util.spec_from_file_location('frames',ROOT/'qualify_canvas_control.py')
f=importlib.util.module_from_spec(spec);spec.loader.exec_module(f)
rows=[]
for case in ('candidate_plane','candidate_old_plane'):
    folder=ROOT/'frame_sequence01'/case
    tree=m.ET.parse(folder/'world.sdf')
    pose=np.array(list(map(float,tree.find("world/model[@name='sensor']/pose").text.split())))
    rot=m.Rotation.from_euler('xyz',pose[3:]).as_matrix()
    floor=float(tree.find("world/model[@name='floor']/pose").text.split()[2])
    xyz,finite=f.frames(folder)[1]
    with np.errstate(invalid='ignore'):
        world=xyz@rot.T+pose[:3]
    for camera in range(3):
        cols=np.arange(360)[None,:]
        mask=finite&(cols//120==camera)&(np.linalg.norm(xyz,axis=-1)<10)&(np.abs(world[...,:2])<9).all(axis=-1)&(np.abs(world[...,2]-floor)<.001)
        points=world[mask]
        design=np.column_stack([points[:,:2],np.ones(len(points))])
        coef,_,_,_=np.linalg.lstsq(design,points[:,2]-floor,rcond=None)
        residual=points[:,2]-floor-design@coef
        rows.append(dict(case=case,camera=camera,samples=len(points),
            height_slope_xy_intercept=coef.tolist(),fit_residual_max_m=float(np.abs(residual).max()),
            fit_residual_rms_m=float(np.sqrt(np.mean(residual**2)))))
(ROOT/'planar_fits.json').write_text(json.dumps(rows,indent=2)+'\n')
print(json.dumps(rows,indent=2))
