#!/usr/bin/env python3
"""Find retained measured endpoints compatible with archived occupied cells.

No simulator queries, mesh truth, catalog dimensions, map writes or inference of
unrecorded history. Receipts and acquisition-time TF qualify compatible hits.
"""
import argparse, collections, hashlib, json, sqlite3
from pathlib import Path
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from uld_occ_observer.msg import UpdateReceipt
from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import read_object

p=argparse.ArgumentParser();p.add_argument('--bag-dir',type=Path,required=True);p.add_argument('--store',type=Path,required=True);p.add_argument('--snapshot',required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
snap=read_object(a.store,a.snapshot);v=snap['volume'];r=v['resolution'];origin=np.array([*v['origin_xy'],v['floor_z']]);shape=(v['nz'],v['ny'],v['nx'])
states=np.frombuffer(v['states'],dtype=np.uint8).reshape(shape) if isinstance(v['states'],bytes) else np.asarray(v['states']).reshape(shape)
targets={(int(x),int(y),0) for y,x in np.argwhere(states[0]==2)}
files=sorted(a.bag_dir.glob('*.db3'));buffers=Buffer(cache_time=Duration(seconds=1000));tf_seen=set();tf_total=0;receipts={};clouds=[];input_files=[]
for f in files:
 conn=sqlite3.connect(f.resolve().as_uri()+'?mode=ro',uri=True);topics=dict((i,(n,t)) for i,n,t in conn.execute('select id,name,type from topics'))
 input_files.append(dict(path=str(f),bytes=f.stat().st_size))
 for tid,(name,kind) in topics.items():
  if name not in ['/tf','/tf_static','/uld_occ_observer/receipts','/luggage/observation/lidar_points','/luggage/observation/optical_points']:continue
  for mid,stamp,raw in conn.execute('select id,timestamp,data from messages where topic_id=? order by timestamp',(tid,)):
   if name.startswith('/tf'):
    h=hashlib.sha256(raw).hexdigest()
    if h in tf_seen:continue
    tf_seen.add(h)
    for tf in deserialize_message(raw,TFMessage).transforms:
     if name=='/tf_static':buffers.set_transform_static(tf,'archived-measured-tf')
     else:buffers.set_transform(tf,'archived-measured-tf')
     tf_total+=1
   elif name=='/uld_occ_observer/receipts':
    m=deserialize_message(raw,UpdateReceipt)
    if m.status=='INTEGRATED' and str(m.identity.epoch)==str(snap['confirmed_record']['epoch']):
     receipts[(m.sensor_id,m.input_stamp_ns)]=dict(revision=m.identity.map_revision,observed_revision=m.identity.observed_revision,geometry_hash=m.identity.geometry_hash)
   else:clouds.append((str(f),mid,name,stamp))
 conn.close()
Rwc=rotation(snap['world_from_container']['quaternion_xyzw']);twc=np.array(snap['world_from_container']['translation']);seen=set();stats=collections.Counter();hits={str(key):dict(index=list(key),count=0,compatible_integrated_count=0,samples=[],min_height_m=None,max_height_m=None) for key in sorted(targets)};connections={}
for fname,mid,topic,bagstamp in clouds:
 conn=connections.setdefault(fname,sqlite3.connect(Path(fname).resolve().as_uri()+'?mode=ro',uri=True))
 raw=conn.execute('select data from messages where id=?',(mid,)).fetchone()[0];digest=hashlib.sha256(raw).hexdigest()
 if digest in seen:continue
 seen.add(digest);m=deserialize_message(raw,PointCloud2);stamp=m.header.stamp.sec*1000000000+m.header.stamp.nanosec;sensor='livox' if 'lidar' in topic else 'd555'
 try:tf=buffers.lookup_transform('world',m.header.frame_id,Time(nanoseconds=stamp))
 except TransformException:
  stats['missing_tf']+=1;continue
 q=tf.transform.rotation;t=tf.transform.translation;Rws=rotation((q.x,q.y,q.z,q.w));tws=np.array([t.x,t.y,t.z])
 cloud=point_cloud2.read_points(m,field_names=['x','y','z'],skip_nans=False)
 points=np.column_stack([cloud[n] for n in ['x','y','z']]).astype(float);valid=np.isfinite(points).all(axis=1);ids=np.flatnonzero(valid);points=points[valid]
 transformed=(points@Rws.T+tws-twc)@Rwc
 # Exact observed numeric projection; no new physical tolerance or floor snapping.
 indices=np.floor((transformed-origin)/r).astype(np.int64);receipt=receipts.get((sensor,stamp));qualified=receipt is not None and receipt['revision']<=snap['confirmed_record']['map_revision'] and receipt['geometry_hash']==snap['confirmed_record']['geometry_hash']
 for key in targets:
  match=np.flatnonzero(np.all(indices==key,axis=1))
  if not len(match):continue
  h=hits[str(key)];height=transformed[match,2]-origin[2];h['count']+=len(match);h['compatible_integrated_count']+=len(match) if qualified else 0
  h['min_height_m']=float(height.min()) if h['min_height_m'] is None else min(h['min_height_m'],float(height.min()));h['max_height_m']=float(height.max()) if h['max_height_m'] is None else max(h['max_height_m'],float(height.max()))
  for i in match[:max(0,10-len(h['samples']))]:
   h['samples'].append(dict(bag=fname,message_row=mid,cloud_sha256=digest,topic=topic,frame=m.header.frame_id,stamp_ns=stamp,point_index=int(ids[i]),sensor_point=points[i].tolist(),container_point=transformed[i].tolist(),receipt=receipt,qualified_compatible=qualified,world_from_sensor=dict(translation=tws.tolist(),quaternion_xyzw=[q.x,q.y,q.z,q.w])))
 stats['unique_clouds']+=1;stats['finite_points']+=len(points);stats['qualified_clouds']+=qualified
for conn in connections.values():conn.close()
out=dict(scope='compatible archived measured endpoints, not unique historical write causality',snapshot=a.snapshot,world_from_container=snap['world_from_container'],input_files=input_files,stats=dict(stats),transforms=tf_total,targets=list(hits.values()))
a.out.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(dict(stats=out['stats'],targets=[{k:v for k,v in x.items() if k!='samples'} for x in out['targets']]),indent=2))
