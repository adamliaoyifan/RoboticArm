"""Finite-world measurements; retained failures are never reclassified as passes."""
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parent

def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    result=importlib.util.module_from_spec(spec);spec.loader.exec_module(result)
    return result

frames=module('frames',ROOT/'qualify_canvas_control.py').frames
plane=module('plane',ROOT/'measure_frame_sequence.py').finite_plane
box=module('box',ROOT.parent.parents[1]/'g3_failure_review/lidar_plane_controls/analyze.py').first_box

def scene(folder):
    tree=ET.parse(folder/'world.sdf')
    pose=np.array(list(map(float,tree.find("world/model[@name='sensor']/pose").text.split())))
    rotation=Rotation.from_euler('xyz',pose[3:]).as_matrix()
    floor=float(tree.find("world/model[@name='floor']/pose").text.split()[2])
    lidar=tree.find("world/model[@name='sensor']/link/sensor/lidar")
    axes=[]
    for name in ('horizontal','vertical'):
        node=lidar.find('scan/'+name)
        axes.append(np.linspace(float(node.findtext('min_angle')),float(node.findtext('max_angle')),int(node.findtext('samples'))))
    h,v=np.meshgrid(*axes)
    directions=np.stack([np.cos(v)*np.cos(h),np.cos(v)*np.sin(h),np.sin(v)],axis=-1)@rotation.T
    half=np.array(list(map(float,tree.find("world/model[@name='floor']/link/visual/geometry/plane/size").text.split())))/2
    floor_range=plane(pose[:3],directions,floor,half)
    block=tree.find("world/model[@name='raised']")
    hit=np.full(floor_range.shape,np.inf);interior=np.zeros(hit.shape,dtype=bool)
    if block is not None:
        center=np.array(list(map(float,block.findtext('pose').split())))[:3]
        half_box=np.array(list(map(float,block.findtext('link/visual/geometry/box/size').split())))/2
        lower,upper=center-half_box,center+half_box
        hit=box(pose[:3],directions.reshape(-1,3),lower,upper).reshape(floor_range.shape)
        with np.errstate(invalid='ignore'):
            hit_xyz=pose[:3]+directions*hit[...,None]
        interior=(hit<floor_range)&(np.abs(hit_xyz[...,2]-upper[2])<1e-8)&(np.abs(hit_xyz[...,:2]-center[:2])<half_box[:2]*.5).all(axis=-1)
    truth=np.minimum(floor_range,hit)
    valid=np.isfinite(truth)&(truth>=float(lidar.findtext('range/min')))&(truth<=float(lidar.findtext('range/max')))
    return pose,rotation,floor,truth,valid,interior,h,v

if __name__=='__main__':
    # Analytic control before any experimental result is decoded.
    assert np.allclose(box(np.array([0,0,2]),np.array([[0,0,-1],[0,0,1]]),np.array([-.5]*3),np.array([.5]*3)),[1.5,np.inf])
    rows=[]
    for folder in sorted((ROOT/'projection_control01').glob('*/manifest.json')):
        folder=folder.parent
        pose,rotation,floor,truth,known,interior,h,v=scene(folder)
        center=np.array([.385,-.215]) if folder.name.startswith('old_') else np.array([.4664238147512805,-.5590820042791693])
        for i,(xyz,finite) in enumerate(frames(folder)):
            xyz=xyz.astype(float)
            with np.errstate(invalid='ignore',divide='ignore'):
                world=xyz@rotation.T+pose[:3]
                ranges=np.linalg.norm(xyz,axis=-1)
                horizontal=(np.arctan2(xyz[...,1],xyz[...,0])-h+np.pi)%(2*np.pi)-np.pi
                vertical=np.arctan2(xyz[...,2],np.hypot(xyz[...,0],xyz[...,1]))-v
                errors=np.abs(ranges-truth)
            roi=known&finite&(np.abs(world[...,:2]-center)<.1).all(axis=-1)
            height=np.abs(world[...,2][roi]-floor)
            measured=finite&interior
            values=errors[measured]
            rows.append(dict(case=folder.name,frame=i+1,finite=int(finite.sum()),
                false_finite_count=int((finite&~known).sum()),missed_hit_count=int((known&~finite).sum()),
                ROI_samples=int(roi.sum()),ROI_height_max_m=float(height.max()) if len(height) else None,
                ROI_pass=bool(len(height) and height.max()<=.00002) if 'plane' in folder.name else None,
                interior_samples=int(measured.sum()),interior_error_max_m=float(values.max()) if len(values) else None,
                interior_status=('pass' if values.max()<=.001 else 'fail') if len(values) else 'not_evaluated',
                direction_error_max_rad=float(max(np.abs(horizontal[finite]).max(),np.abs(vertical[finite]).max())),
                full_known_range_error_max_m=float(errors[finite&known].max())))
    output=dict(measurements=rows,scored_units=0,product_adoption='pending complete controls',
        limitation='raw counts retain raster boundary errors; no infinite-plane extrapolation')
    (ROOT/'projection_control01/measurements.json').write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps(output))
