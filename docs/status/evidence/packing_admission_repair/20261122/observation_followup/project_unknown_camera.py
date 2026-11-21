#!/usr/bin/env python3
"""Project archived unknown voxel corners using exact measured CameraInfo/TF.

No hypothetical visibility authorizes free space. A voxel outside one common
frustum plane is outside this measured pinhole view; an in-frustum voxel may
still be occluded or have no return. No native integration/admission is run.
"""
import hashlib
import json
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import read_object

ROOT=Path(__file__).resolve().parent
RUN=Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE=RUN/'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def main():
    blocker=json.loads((ROOT.parent/'engineering/release_blockers/summary.json').read_text())
    snapshot=read_object(STORE,blocker['snapshot'])
    rows=[json.loads(line) for line in (ROOT/'measured_ray_cohorts/clouds.jsonl').read_text().splitlines()]
    chosen=[row for row in rows if row['sensor']=='d555' and row['before_snapshot']
            and row.get('hull_crossing_segments',0)>0]
    assert len(chosen)==10
    wanted={row['stamp_ns'] for row in chosen}
    camera_info={}
    buffer=Buffer(cache_time=Duration(seconds=1000))
    seen=set()
    for path in sorted((RUN/'sensor_window').glob('*.db3')):
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as connection:
            topics={tid:name for tid,name in connection.execute('select id,name from topics')}
            for tid,name in topics.items():
                if name not in ('/tf','/tf_static','/luggage/preprocessed/camera/depth/camera_info'):
                    continue
                for (raw,) in connection.execute('select data from messages where topic_id=? order by timestamp',(tid,)):
                    digest=hashlib.sha256(raw).hexdigest()
                    if digest in seen:
                        continue
                    seen.add(digest)
                    if name.endswith('camera_info'):
                        info=deserialize_message(raw,CameraInfo)
                        stamp=info.header.stamp.sec*1000000000+info.header.stamp.nanosec
                        if stamp in wanted:
                            assert stamp not in camera_info
                            camera_info[stamp]=(info,dict(bag=str(path),cdr_sha256=digest))
                    else:
                        for transform in deserialize_message(raw,TFMessage).transforms:
                            if name=='/tf_static':
                                buffer.set_transform_static(transform,'retained-measured-tf')
                            else:
                                buffer.set_transform(transform,'retained-measured-tf')
    assert set(camera_info)==wanted,'EXACT_STAMP_CAMERA_INFO_MISSING'
    volume=snapshot['volume']
    grid_origin=np.array([*volume['origin_xy'],volume['floor_z']])
    keys=np.asarray(blocker['overlapping_voxels']['unknown'])
    corners=grid_origin+(keys[:,None,:]+np.asarray([[x,y,z] for x in (0,1)
                                                   for y in (0,1) for z in (0,1)]))*volume['resolution']
    centers=grid_origin+(keys+.5)*volume['resolution']
    world_axes=rotation(snapshot['world_from_container']['quaternion_xyzw'])
    world_origin=np.asarray(snapshot['world_from_container']['translation'])
    results=[]
    for row in chosen:
        info,provenance=camera_info[row['stamp_ns']]
        assert info.header.frame_id==row['frame'],'CAMERA_INFO_FRAME_MISMATCH'
        assert not np.any(np.asarray(info.d)),'NONZERO_DISTORTION_REQUIRES_RECTIFIED_MODEL'
        assert info.k[0]>0 and info.k[4]>0
        transform=buffer.lookup_transform('world',row['frame'],Time(nanoseconds=row['stamp_ns']))
        q,t=transform.transform.rotation,transform.transform.translation
        sensor_axes=rotation((q.x,q.y,q.z,q.w))
        sensor_origin=np.array([t.x,t.y,t.z])
        local=(corners@world_axes.T+world_origin-sensor_origin)@sensor_axes
        center_local=(centers@world_axes.T+world_origin-sensor_origin)@sensor_axes
        # Homogeneous halfspaces avoid dividing corners behind the camera.
        z=local[:,:,2]
        projected_u=info.k[0]*local[:,:,0]+info.k[2]*z
        projected_v=info.k[4]*local[:,:,1]+info.k[5]*z
        outside_planes=np.column_stack((np.all(z<=0,axis=1),
            np.all(projected_u<0,axis=1),np.all(projected_u>info.width*z,axis=1),
            np.all(projected_v<0,axis=1),np.all(projected_v>info.height*z,axis=1)))
        wholly_outside=np.any(outside_planes,axis=1)
        center_u=info.k[0]*center_local[:,0]/center_local[:,2]+info.k[2]
        center_v=info.k[4]*center_local[:,1]/center_local[:,2]+info.k[5]
        center_inside=(center_local[:,2]>0)&(center_u>=0)&(center_u<info.width)&(center_v>=0)&(center_v<info.height)
        with sqlite3.connect(Path(row['bag']).resolve().as_uri()+'?mode=ro',uri=True) as connection:
            raw=connection.execute('select data from messages where id=?',(row['message_row'],)).fetchone()[0]
        assert hashlib.sha256(raw).hexdigest()==row['cloud_sha256']
        cloud=deserialize_message(raw,PointCloud2)
        values=point_cloud2.read_points(cloud,field_names=['x','y','z'],skip_nans=False)
        points=np.column_stack([values[name] for name in ('x','y','z')]).astype(float)
        assert np.isfinite(points).all() and np.all(points[:,2]>0)
        pixels=points[:,:2]/points[:,2,None]*np.array([info.k[0],info.k[4]])+np.array([info.k[2],info.k[5]])
        observed_inside=(pixels[:,0]>=0)&(pixels[:,0]<info.width)&(pixels[:,1]>=0)&(pixels[:,1]<info.height)
        # Float32 deprojection can project pixel zero to a tiny negative.
        # Qualify the original integer pixel by byte-exact forward roundtrip,
        # rather than introducing a geometric/image-boundary tolerance.
        integer_pixels=np.rint(pixels).astype(np.float32)
        depth=points[:,2].astype(np.float32)
        reconstructed=np.column_stack(((integer_pixels[:,0]-np.float32(info.k[2]))*depth/np.float32(info.k[0]),
            (integer_pixels[:,1]-np.float32(info.k[5]))*depth/np.float32(info.k[4]),depth))
        exact_roundtrip=np.all(reconstructed==points.astype(np.float32),axis=1)
        integer_inside=(integer_pixels[:,0]>=0)&(integer_pixels[:,0]<info.width)&(integer_pixels[:,1]>=0)&(integer_pixels[:,1]<info.height)
        result=dict(stamp_ns=row['stamp_ns'],receipt=row['receipt'],
            camera_info=dict(width=info.width,height=info.height,k=list(info.k),frame=info.header.frame_id,**provenance),
            camera_origin_container=row['origin_container'],unknown_voxels=len(keys),
            whole_voxels_outside_frustum=int(wholly_outside.sum()),
            centers_inside_frustum=int(center_inside.sum()),
            outside_planes={name:int(outside_planes[:,i].sum()) for i,name in enumerate(('behind','left','right','top','bottom'))},
            projection_control_observed_points=len(points),
            projection_control_points_inside_image=int(observed_inside.sum()),
            projection_control_integer_pixels_inside=int(integer_inside.sum()),
            projection_control_exact_forward_roundtrips=int(exact_roundtrip.sum()),
            observed_float_projection_min=pixels.min(axis=0).tolist(),
            observed_float_projection_max=pixels.max(axis=0).tolist(),
            cells=[dict(index=key.tolist(),whole_outside=bool(outside),center_inside=bool(inside),
                        center_pixel=[float(u),float(v)],center_depth_z=float(depth))
                   for key,outside,inside,u,v,depth in zip(keys,wholly_outside,center_inside,center_u,center_v,center_local[:,2])])
        results.append(result)
        (ROOT/'camera_projection_progress.json').write_text(json.dumps(results,indent=2)+'\n')
        assert np.all(integer_inside & exact_roundtrip),'MEASURED_PINHOLE_PIXEL_ROUNDTRIP_FAILED'
    (ROOT/'unknown_camera_projection.json').write_text(json.dumps(dict(
        scope='exact-stamp measured pinhole projection; inside is not visibility or free evidence',
        snapshot=blocker['snapshot'],frames=results,native_integrations=0,admission_calls=0),indent=2)+'\n')
    print(json.dumps([dict(stamp_ns=row['stamp_ns'],whole_outside=row['whole_voxels_outside_frustum'],
                           centers_inside=row['centers_inside_frustum']) for row in results]))


if __name__=='__main__':
    main()
