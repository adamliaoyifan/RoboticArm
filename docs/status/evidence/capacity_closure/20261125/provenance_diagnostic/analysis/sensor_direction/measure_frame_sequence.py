"""Measure every captured frame against the SDF's finite plane and scan grid."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parent

def finite_plane(origin, directions, height, half_size):
    with np.errstate(invalid='ignore',divide='ignore'):
        distance=(height-origin[2])/directions[...,2]
        hit=origin+directions*distance[...,None]
    return np.where((distance>0)&(np.abs(hit[...,:2])<=half_size).all(axis=-1),distance,np.inf)

def measure(folder):
    manifest=json.loads((folder/'manifest.json').read_text())
    tree=ET.parse(folder/'world.sdf')
    pose=np.array(list(map(float,tree.find("world/model[@name='sensor']/pose").text.split())))
    rotation=Rotation.from_euler('xyz',pose[3:]).as_matrix()
    floor=float(tree.find("world/model[@name='floor']/pose").text.split()[2])
    size=np.array(list(map(float,tree.find("world/model[@name='floor']/link/visual/geometry/plane/size").text.split())))
    lidar=tree.find("world/model[@name='sensor']/link/sensor/lidar")
    axes=[]
    for name in ('horizontal','vertical'):
        axis=lidar.find('scan/'+name)
        axes.append(np.linspace(float(axis.findtext('min_angle')),float(axis.findtext('max_angle')),int(axis.findtext('samples'))))
    h,v=np.meshgrid(*axes)
    directions=np.stack([np.cos(v)*np.cos(h),np.cos(v)*np.sin(h),np.sin(v)],axis=-1)@rotation.T
    truth=finite_plane(pose[:3],directions,floor,size/2)
    near=float(lidar.findtext('range/min'));far=float(lidar.findtext('range/max'))
    expected_valid=np.isfinite(truth)&(truth>=near)&(truth<=far)
    center=np.array([.385,-.215]) if 'old_plane' in folder.name else np.array([.4664238147512805,-.5590820042791693])
    expected_points=pose[:3]+directions*truth[...,None]
    roi=expected_valid&(np.abs(expected_points[...,:2]-center)<.1).all(axis=-1)
    rows=[]
    for record in manifest['frame_files']:
        raw=(folder/record['path']).read_bytes()
        assert hashlib.sha256(raw).hexdigest()==record['sha256']
        cloud=json.loads(raw);fields={f['name']:f for f in cloud['field']}
        xyz=np.stack([np.ndarray((cloud['height'],cloud['width']),dtype='<f4',
            buffer=base64.b64decode(cloud['data']),offset=fields[k].get('offset',0),
            strides=(cloud['rowStep'],cloud['pointStep'])) for k in ('x','y','z')],axis=-1).astype(float)
        assert xyz.shape==directions.shape
        finite=np.isfinite(xyz).all(axis=-1)
        with np.errstate(invalid='ignore'):
            world=xyz@rotation.T+pose[:3]
        ranges=np.linalg.norm(xyz,axis=-1)
        mask=roi&finite
        heights=np.abs(world[...,2][mask]-floor)
        known=finite&expected_valid
        rows.append(dict(frame=record['path'],stamp=cloud.get('header',{}).get('stamp'),
            finite=int(finite.sum()),false_finite_count=int((finite&~expected_valid).sum()),
            missed_hit_count=int((~finite&expected_valid).sum()),
            ROI_samples=int(mask.sum()),ROI_height_max_m=float(heights.max()) if len(heights) else None,
            ROI_pass=bool(len(heights) and heights.max()<=.00002),
            range_max_m=float(np.abs(ranges[known]-truth[known]).max()),
            max_finite_plane_height_error_m=float(np.abs(world[...,2][known]-floor).max())))
    return dict(case=folder.name,frames=rows)

if __name__=='__main__':
    # Analytic qualification before opening any captured clouds.
    got=finite_plane(np.array([0.,0.,1.]),np.array([[0,0,-1],[0,0,1],[2,0,-1],[.5,0,-1]]),0.,np.ones(2))
    assert np.allclose(got,[1,np.inf,np.inf,1])
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    args=parser.parse_args()
    cases=sorted(p.parent for p in args.root.glob('*/manifest.json'))
    result=dict(analytic_controls_passed=4,cases=[measure(p) for p in cases],
        limitation='finite plane and exact declared angular grid; no product/capacity verdict')
    (args.root/'sequence_measurements.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
