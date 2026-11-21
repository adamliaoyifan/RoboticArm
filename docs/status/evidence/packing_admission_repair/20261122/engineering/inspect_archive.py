#!/usr/bin/env python3
"""Inspect retained measured streams only; no GT/spawn/model queries."""
from pathlib import Path
import json,sqlite3
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from uld_occ_observer.msg import UpdateReceipt
root=Path(__file__).resolve().parent
inv=json.loads((root/'sensor_inventory.json').read_text()); out=[]
for item in inv:
 conn=sqlite3.connect(Path(item['file']).resolve().as_uri()+'?mode=ro',uri=True); info=dict(file=item['file'],topics={})
 for tid,name,kind in item['topics']:
  if name not in ['/tf_static','/tf','/luggage/observation/lidar_points','/uld_occ_observer/receipts']:continue
  samples=conn.execute('select timestamp,data from messages where topic_id=? order by timestamp limit 1',(tid,)).fetchall()
  if not samples:continue
  stamp,raw=samples[0]
  if name.startswith('/tf'):
   m=deserialize_message(raw,TFMessage);v=[dict(parent=t.header.frame_id,child=t.child_frame_id,stamp=t.header.stamp.sec+t.header.stamp.nanosec*1e-9,translation=[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z]) for t in m.transforms]
  elif kind=='sensor_msgs/msg/PointCloud2':
   m=deserialize_message(raw,PointCloud2);v=dict(frame=m.header.frame_id,stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,shape=[m.width,m.height],fields=[x.name for x in m.fields])
  else:
   m=deserialize_message(raw,UpdateReceipt);v=dict(sensor=m.sensor_id,observation=m.observation_id,stamp=m.input_stamp_ns,revision=m.identity.map_revision,epoch=m.identity.epoch)
  info['topics'][name]=dict(bag_stamp=stamp,data=v)
 out.append(info);conn.close()
(root/'archive_inspection.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out[:2],indent=2))
