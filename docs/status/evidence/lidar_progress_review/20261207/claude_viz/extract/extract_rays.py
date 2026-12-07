import sys, sqlite3, glob, numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
from rclpy.time import Time
from rclpy.duration import Duration
run, topic, tag = sys.argv[1], sys.argv[2], sys.argv[3]
step=int(sys.argv[4]) if len(sys.argv)>4 else 1
R='/home/adamliao/work/elfin_humble_ws/docs/status/evidence/'+run+'/'
buf=Buffer(cache_time=Duration(seconds=1e7)); clouds=[]
for f in sorted(glob.glob(R+'sensor_window/*.db3')):
    con=sqlite3.connect('file:%s?mode=ro'%f, uri=True)
    ids={n:t for t,n in con.execute('select id,name from topics')}
    if '/tf_static' in ids:
        for (d,) in con.execute('select data from messages where topic_id=?',(ids['/tf_static'],)):
            for t in deserialize_message(d,TFMessage).transforms: buf.set_transform_static(t,'bag')
    if '/tf' in ids:
        for (d,) in con.execute('select data from messages where topic_id=? order by timestamp',(ids['/tf'],)):
            for t in deserialize_message(d,TFMessage).transforms: buf.set_transform(t,'bag')
    if topic in ids:
        for (d,) in con.execute('select data from messages where topic_id=? order by timestamp',(ids[topic],)):
            m=deserialize_message(d,PointCloud2)
            off={fl.name:fl.offset for fl in m.fields}
            a=np.frombuffer(m.data,dtype=np.uint8).reshape(-1,m.point_step)
            xyz=np.stack([a[:,off[n]:off[n]+4].view('<f4')[:,0] for n in 'xyz'],axis=1).astype(np.float64)
            clouds.append((m.header.stamp.sec*10**9+m.header.stamp.nanosec, m.header.frame_id, xyz))
    con.close()
clouds.sort(key=lambda c:c[0]); clouds=clouds[::step]
origins=[]; stamps=[]; parts=[]; fails=0; rots=[]; raw=[]
for stamp,frame,xyz in clouds:
    try: tr=buf.lookup_transform('container_link', frame, Time(nanoseconds=stamp))
    except Exception as e:
        fails+=1; continue
    t=tr.transform.translation; q=tr.transform.rotation
    x,y,z,w=q.x,q.y,q.z,q.w
    Rm=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    parts.append((xyz@Rm.T+np.array([t.x,t.y,t.z])).astype(np.float32)); origins.append([t.x,t.y,t.z]); stamps.append(stamp); rots.append(Rm); raw.append(xyz.astype(np.float32))
P=np.concatenate(parts); offs=np.cumsum([0]+[len(p) for p in parts])
np.savez('/tmp/box4/rays_%s.npz' % tag, points=P, offsets=offs, origins=np.array(origins), stamps=np.array(stamps), rotations=np.array(rots), raw_points=np.concatenate(raw))
print(tag, '| frames', len(origins), '| lookup failures', fails, '| points', len(P), '| frame', clouds[0][1], '| sim time %.1f..%.1f s' % (stamps[0]/1e9, stamps[-1]/1e9))
