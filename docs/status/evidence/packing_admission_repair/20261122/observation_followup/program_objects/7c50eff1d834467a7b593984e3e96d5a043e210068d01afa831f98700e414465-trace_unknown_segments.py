#!/usr/bin/env python3
"""Intersect retained pre-snapshot measured segments with actual unknown voxels.

The continuous intersection is diagnostic. It is not OctoMap DDA parity or an
instruction to turn an unknown cell free. Original inputs remain read-only.
"""
from collections import Counter
import hashlib
import json
from pathlib import Path
import sqlite3
import time

import numpy as np
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
import yaml

from analyze_observed_rays import controls, intervals
from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import read_object

ROOT = Path(__file__).resolve().parent
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE = RUN/'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def main():
    started = time.monotonic()
    controls()
    blockers = json.loads((ROOT.parent/'engineering/release_blockers/summary.json').read_text())
    snapshot = read_object(STORE, blockers['snapshot'])
    volume = snapshot['volume']
    resolution = volume['resolution']
    grid_origin = np.array([*volume['origin_xy'],volume['floor_z']])
    keys = np.asarray(blockers['overlapping_voxels']['unknown'],dtype=int)
    lowers, uppers = grid_origin+keys*resolution, grid_origin+(keys+1)*resolution
    active = np.frombuffer(volume['active'],dtype=np.uint8).reshape(volume['nz'],volume['ny'],volume['nx'])
    states = np.frombuffer(volume['states'],dtype=np.uint8).reshape(active.shape)
    source_rows = [json.loads(line) for line in (ROOT/'measured_ray_cohorts/clouds.jsonl').read_text().splitlines()]
    eligible = [row for row in source_rows if row['before_snapshot'] and row['status']=='ANALYZED'
                and row['release_crossing_segments'] > 0]
    buffer, seen_tf = Buffer(cache_time=Duration(seconds=1000)), set()
    for path in sorted((RUN/'sensor_window').glob('*.db3')):
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as connection:
            topics = {tid:name for tid,name in connection.execute('select id,name from topics')}
            for tid,name in topics.items():
                if name not in ('/tf','/tf_static'):
                    continue
                for (raw,) in connection.execute('select data from messages where topic_id=? order by timestamp',(tid,)):
                    digest=hashlib.sha256(raw).hexdigest()
                    if digest in seen_tf:
                        continue
                    seen_tf.add(digest)
                    for transform in deserialize_message(raw,TFMessage).transforms:
                        if name=='/tf_static':
                            buffer.set_transform_static(transform,'retained-measured-tf')
                        else:
                            buffer.set_transform(transform,'retained-measured-tf')
    config_path=RUN/'runtime/map_owner/5918f8905a3bb8e6c981a0cce87cb4b26f02c0bc2c2d8997bf3facfb5718b67c/observer.yaml'
    config=yaml.safe_load(config_path.read_text())
    axes=np.asarray(blockers['release_axes_container'])
    center=np.asarray(blockers['release_centre_container'])
    normals=np.vstack((axes.T,-axes.T))
    limits=np.tile(np.asarray(blockers['conservative_dimensions_wdh'])/2,2)+normals@center
    world_axes=rotation(snapshot['world_from_container']['quaternion_xyzw'])
    world_origin=np.asarray(snapshot['world_from_container']['translation'])
    hit_counts={sensor:np.zeros(len(keys),dtype=np.int64) for sensor in ('d555','livox')}
    witnesses={}
    frame_rows=[]
    for row in eligible:
        with sqlite3.connect(Path(row['bag']).resolve().as_uri()+'?mode=ro',uri=True) as connection:
            raw=connection.execute('select data from messages where id=?',(row['message_row'],)).fetchone()[0]
        assert hashlib.sha256(raw).hexdigest()==row['cloud_sha256']
        message=deserialize_message(raw,PointCloud2)
        transform=buffer.lookup_transform('world',message.header.frame_id,Time(nanoseconds=row['stamp_ns']))
        q,t=transform.transform.rotation,transform.transform.translation
        sensor_axes=rotation((q.x,q.y,q.z,q.w))
        sensor_origin=np.array([t.x,t.y,t.z])
        origin=(sensor_origin-world_origin)@world_axes
        cloud=point_cloud2.read_points(message,field_names=['x','y','z'],skip_nans=False)
        points=np.column_stack([cloud[name] for name in ('x','y','z')]).astype(float)
        valid=np.isfinite(points).all(axis=1)
        if row['sensor']=='livox':
            valid &= np.any(points!=0,axis=1)
        else:
            valid &= (points[:,2]>=config['depth_z_min_m']) & (points[:,2]<=config['depth_z_max_m'])
        indices=np.flatnonzero(valid)
        endpoints=(points[valid]@sensor_axes.T+sensor_origin-world_origin)@world_axes
        selected,box_lower,box_upper=intervals(origin,endpoints,normals,limits)
        assert int(selected.sum())==row['release_crossing_segments']
        original_indices=indices[selected]
        endpoints=endpoints[selected]
        directions=endpoints-origin
        box_lower,box_upper=box_lower[selected],box_upper[selected]
        touched=Counter()
        for cell_i,(low,high) in enumerate(zip(lowers,uppers)):
            first,last=box_lower.copy(),box_upper.copy()
            valid=np.ones(len(endpoints),dtype=bool)
            for axis in range(3):
                speed=directions[:,axis]
                parallel=speed==0
                valid &= ~(parallel & ((origin[axis]<=low[axis]) | (origin[axis]>=high[axis])))
                near=np.divide(low[axis]-origin[axis],speed,out=np.zeros_like(speed),where=~parallel)
                far=np.divide(high[axis]-origin[axis],speed,out=np.zeros_like(speed),where=~parallel)
                first=np.maximum(first,np.where(parallel,-np.inf,np.minimum(near,far)))
                last=np.minimum(last,np.where(parallel,np.inf,np.maximum(near,far)))
            passing=np.flatnonzero(valid & (first<last))
            if not len(passing):
                continue
            hit_counts[row['sensor']][cell_i]+=len(passing)
            touched['voxel_ray_pairs']+=len(passing)
            touched['voxels']+=1
            key=(row['sensor'],cell_i)
            if key not in witnesses:
                chosen=passing[np.argmax(last[passing]-first[passing])]
                witnesses[key]=dict(sensor=row['sensor'],cell_index=keys[cell_i].tolist(),
                    bag=row['bag'],message_row=row['message_row'],stamp_ns=row['stamp_ns'],
                    cloud_sha256=row['cloud_sha256'],point_index=int(original_indices[chosen]),
                    ray_origin_container=origin.tolist(),ray_endpoint_container=endpoints[chosen].tolist(),
                    overlap_length_m=float((last[chosen]-first[chosen])*np.linalg.norm(directions[chosen])),
                    receipt=row['receipt'])
        frame_rows.append(dict(sensor=row['sensor'],stamp_ns=row['stamp_ns'],
            release_crossing_segments=row['release_crossing_segments'],**dict(touched)))
    result=dict(scope='continuous segment/unknown-voxel/release-enclosure overlap; native DDA not evaluated',
        snapshot=blockers['snapshot'],unknown_voxels=len(keys),
        unknown_active_voxels=int(active[keys[:,2],keys[:,1],keys[:,0]].sum()),
        original_unknown_states=states[keys[:,2],keys[:,1],keys[:,0]].tolist(),
        retained_pre_snapshot_clouds=sum(row['before_snapshot'] for row in source_rows),
        eligible_clouds=len(eligible),frames=frame_rows,
        voxel_results=[dict(index=key.tolist(),**{sensor:int(counts[i]) for sensor,counts in hit_counts.items()})
                       for i,key in enumerate(keys)],
        intersected_voxels={sensor:int(np.count_nonzero(counts)) for sensor,counts in hit_counts.items()},
        witnesses=list(witnesses.values()),native_integrations=0,admission_calls=0,
        elapsed_s=time.monotonic()-started)
    (ROOT/'unknown_segment_intersections.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({key:result[key] for key in ('unknown_voxels','unknown_active_voxels',
        'retained_pre_snapshot_clouds','eligible_clouds','intersected_voxels','elapsed_s')}))


if __name__=='__main__':
    main()
