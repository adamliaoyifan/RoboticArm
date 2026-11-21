#!/usr/bin/env python3
"""Describe a measured near-floor patch without certifying it as empty floor.

The configured floor selects a diagnostic ROI only. Plane residuals from this
same cloud cannot authorize structure labels or prove absence of thin cargo.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import read_object

p=argparse.ArgumentParser()
p.add_argument('--trace',type=Path,required=True)
p.add_argument('--store',type=Path,required=True)
p.add_argument('--out',type=Path,required=True)
a=p.parse_args()
a.out.mkdir(parents=True,exist_ok=False)
trace=json.loads(a.trace.read_text())
snapshot=read_object(a.store,trace['snapshot'])
descriptor=snapshot['surface']['geometry_descriptor']
floor=descriptor['floor_z'];resolution=snapshot['volume']['resolution']
sample=next(s for t in trace['targets'] if t['index']==[28,7,0] for s in t['samples'] if s['qualified_compatible'])
conn=sqlite3.connect(Path(sample['bag']).resolve().as_uri()+'?mode=ro',uri=True)
raw=conn.execute('select data from messages where id=?',(sample['message_row'],)).fetchone()[0]
conn.close()
assert hashlib.sha256(raw).hexdigest()==sample['cloud_sha256']
message=deserialize_message(raw,PointCloud2)
cloud=point_cloud2.read_points(message,field_names=['x','y','z'],skip_nans=False)
points=np.column_stack([cloud[n] for n in ('x','y','z')]).astype(float)
valid=np.isfinite(points).all(axis=1)
Rwc=rotation(trace['world_from_container']['quaternion_xyzw']);twc=np.array(trace['world_from_container']['translation'])
Rws=rotation(sample['world_from_sensor']['quaternion_xyzw']);tws=np.array(sample['world_from_sensor']['translation'])
container=(points[valid]@Rws.T+tws-twc)@Rwc
roi=((np.abs(container[:,0])<descriptor['length']/2)
     &(np.abs(container[:,1])<descriptor['width']/2)
     &(np.abs(container[:,2]-floor)<resolution))
ids=np.flatnonzero(valid)[roi];patch=container[roi]
np.savez_compressed(a.out/'measured_patch.npz',point_indices=ids,container_points=patch)
summary=dict(source_sample=sample,scope='conditioned near-configured-floor patch, not empty-floor calibration',
    snapshot=trace['snapshot'],floor_z_container=floor,roi_half_height_m=resolution,
    selected_points=len(patch),positive_height_points=int(np.count_nonzero(patch[:,2]>floor)),
    height_quantiles_m={str(p):float(np.percentile(patch[:,2]-floor,p)) for p in (0,5,50,95,100)})
if len(patch)>=6:
    training=patch[::2];validation=patch[1::2]
    centre=training.mean(axis=0)
    _,_,vectors=np.linalg.svd(training-centre,full_matrices=False)
    normal=vectors[-1]
    if normal[2]<0:normal=-normal
    residual=(validation-centre)@normal
    summary['plane_hypothesis']=dict(normal_container=normal.tolist(),offset_m=float(-centre@normal),
        training_points=len(training),validation_points=len(validation),
        validation_abs_residual_quantiles_m={str(p):float(np.percentile(abs(residual),p)) for p in (50,95,100)},
        warning='Plane fit does not identify physical material or measured-empty status')
(a.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps({k:v for k,v in summary.items() if k!='source_sample'},sort_keys=True))
