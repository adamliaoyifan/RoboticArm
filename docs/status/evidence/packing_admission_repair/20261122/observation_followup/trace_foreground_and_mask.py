#!/usr/bin/env python3
"""Read actual raw-to-selfmasked points and measure foreground occlusion.

An infinite direction is used only to locate a voxel behind a measured return;
it is never integrated or treated as measured free space past that return.
"""
from collections import Counter
import hashlib
import json
from pathlib import Path
import sqlite3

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

ROOT=Path(__file__).resolve().parent
RUN=Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE=RUN/'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def xyz(message):
    cloud=point_cloud2.read_points(message,field_names=['x','y','z'],skip_nans=False)
    return np.column_stack([cloud[name] for name in ('x','y','z')]).astype(np.float32)


def point_keys(points):
    return np.ascontiguousarray(points).view(np.dtype((np.void,12))).ravel()


def main():
    analytic=controls()
    rows=[json.loads(line) for line in (ROOT/'measured_ray_cohorts/clouds.jsonl').read_text().splitlines()]
    chosen=next(row for row in rows if row['before_snapshot'] and row['sensor']=='d555'
                and row.get('release_crossing_segments',0)>0)
    target_stamp=chosen['stamp_ns']
    buffer,seen,unmasked=Buffer(cache_time=Duration(seconds=1000)),set(),None
    for path in sorted((RUN/'sensor_window').glob('*.db3')):
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as connection:
            topics={tid:name for tid,name in connection.execute('select id,name from topics')}
            for tid,name in topics.items():
                if name not in ('/tf','/tf_static','/luggage/observation/optical_points_unmasked'):
                    continue
                for message_row,raw in connection.execute('select id,data from messages where topic_id=? order by timestamp',(tid,)):
                    digest=hashlib.sha256(raw).hexdigest()
                    if digest in seen:
                        continue
                    seen.add(digest)
                    if name.endswith('unmasked'):
                        message=deserialize_message(raw,PointCloud2)
                        stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
                        if stamp==target_stamp:
                            assert unmasked is None
                            unmasked=(message,dict(bag=str(path),message_row=message_row,cdr_sha256=digest))
                    else:
                        for transform in deserialize_message(raw,TFMessage).transforms:
                            if name=='/tf_static':
                                buffer.set_transform_static(transform,'retained-measured-tf')
                            else:
                                buffer.set_transform(transform,'retained-measured-tf')
    assert unmasked is not None,'EXACT_STAMP_UNMASKED_CLOUD_MISSING'
    with sqlite3.connect(Path(chosen['bag']).resolve().as_uri()+'?mode=ro',uri=True) as connection:
        raw=connection.execute('select data from messages where id=?',(chosen['message_row'],)).fetchone()[0]
    assert hashlib.sha256(raw).hexdigest()==chosen['cloud_sha256']
    masked=deserialize_message(raw,PointCloud2)
    assert masked.header==unmasked[0].header
    raw_points,kept_points=xyz(unmasked[0]),xyz(masked)
    assert np.isfinite(raw_points).all() and np.all(raw_points[:,2]>0)
    assert len(set(point_keys(raw_points).tolist()))==len(raw_points),'NONUNIQUE_POINT_KEY'
    kept=np.isin(point_keys(raw_points),point_keys(kept_points))
    assert int(kept.sum())==len(kept_points),'MASKED_POINTS_NOT_EXACT_SUBSET'
    blockers=json.loads((ROOT.parent/'engineering/release_blockers/summary.json').read_text())
    snapshot=read_object(STORE,blockers['snapshot'])
    v=snapshot['volume']
    grid_origin=np.array([*v['origin_xy'],v['floor_z']])
    keys=np.asarray(blockers['overlapping_voxels']['unknown'])
    low,high=grid_origin+keys*v['resolution'],grid_origin+(keys+1)*v['resolution']
    transform=buffer.lookup_transform('world',masked.header.frame_id,Time(nanoseconds=target_stamp))
    q,t=transform.transform.rotation,transform.transform.translation
    sensor_axes=rotation((q.x,q.y,q.z,q.w))
    sensor_origin=np.array([t.x,t.y,t.z])
    world_axes=rotation(snapshot['world_from_container']['quaternion_xyzw'])
    world_origin=np.asarray(snapshot['world_from_container']['translation'])
    origin=(sensor_origin-world_origin)@world_axes
    endpoints=(raw_points.astype(float)@sensor_axes.T+sensor_origin-world_origin)@world_axes
    config=yaml.safe_load((RUN/'runtime/map_owner/5918f8905a3bb8e6c981a0cce87cb4b26f02c0bc2c2d8997bf3facfb5718b67c/observer.yaml').read_text())
    range_valid=(raw_points[:,2]>=config['depth_z_min_m'])&(raw_points[:,2]<=config['depth_z_max_m'])
    axes=np.asarray(blockers['release_axes_container'])
    center=np.asarray(blockers['release_centre_container'])
    normals=np.vstack((axes.T,-axes.T))
    limits=np.tile(np.asarray(blockers['conservative_dimensions_wdh'])/2,2)+normals@center
    direction_intersects,box_entry,box_exit=intervals(origin,endpoints,normals,limits,max_parameter=np.inf)
    selected=np.flatnonzero(direction_intersects)
    directions=endpoints[selected]-origin
    result_rows=[]
    normals=np.vstack((np.eye(3),-np.eye(3)))
    examples=[]
    for cell_i,(cell_low,cell_high) in enumerate(zip(low,high)):
        _,cell_entry,cell_exit=intervals(origin,endpoints[selected],normals,
                                        np.r_[cell_high,-cell_low],max_parameter=np.inf)
        entry=np.maximum(box_entry[selected],cell_entry)
        exit=np.minimum(box_exit[selected],cell_exit)
        # Parallel-outside rays are not captured by entry/exit alone.
        cell_intersects,_,_=intervals(origin,endpoints[selected],normals,
                                      np.r_[cell_high,-cell_low],max_parameter=np.inf)
        intersects=cell_intersects & (entry<exit)
        finite_segment=intersects & (entry<1)
        foreground=intersects & (entry>1)
        kept_subset=kept[selected]
        range_subset=range_valid[selected]
        row=dict(index=keys[cell_i].tolist(),direction_pixels=int(intersects.sum()),
            finite_segment_pixels=int(finite_segment.sum()),
            kept_valid_finite_segment_pixels=int((finite_segment & kept_subset & range_subset).sum()),
            removed_valid_finite_segment_pixels=int((finite_segment & ~kept_subset & range_subset).sum()),
            foreground_pixels=int(foreground.sum()),
            foreground_removed_pixels=int((foreground & ~kept_subset).sum()),
            foreground_range_rejected_pixels=int((foreground & ~range_subset).sum()))
        result_rows.append(row)
        indices=np.flatnonzero(foreground)
        if len(indices) and len(examples)<8:
            i=int(selected[indices[0]])
            examples.append(dict(index=keys[cell_i].tolist(),point_index=i,
                sensor_point=raw_points[i].tolist(),endpoint_container=endpoints[i].tolist(),
                foreground_t_entry=float(entry[indices[0]]),removed_by_selfmask=not bool(kept[i]),
                range_valid=bool(range_valid[i])))
    summary=dict(scope='one archived aperture frame, measured foreground and actual selfmask subset; not physical robot attribution',
        stamp_ns=target_stamp,unmasked_source=unmasked[1],masked_source=chosen,
        analytic_controls=analytic,
        raw_points=len(raw_points),kept_points=len(kept_points),removed_points=int((~kept).sum()),
        range_rejected_points=int((~range_valid).sum()),
        unknown_voxels=len(keys),voxels_with_direction_pixels=sum(row['direction_pixels']>0 for row in result_rows),
        voxels_with_finite_segments=sum(row['finite_segment_pixels']>0 for row in result_rows),
        voxels_with_kept_valid_segments=sum(row['kept_valid_finite_segment_pixels']>0 for row in result_rows),
        voxels_with_removed_valid_segments=sum(row['removed_valid_finite_segment_pixels']>0 for row in result_rows),
        voxels_with_only_foreground_pixels=sum(row['direction_pixels']>0 and row['foreground_pixels']==row['direction_pixels'] for row in result_rows),
        cells=result_rows,foreground_examples=examples,native_integrations=0,admission_calls=0)
    (ROOT/'foreground_and_mask.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({key:value for key,value in summary.items() if key not in ('cells','foreground_examples','masked_source','unmasked_source')}))


if __name__=='__main__':
    main()
