"""Offline audit of immutable g8 receipts; no ROS node/service/simulation."""
from pathlib import Path
import collections, hashlib, json, sqlite3, subprocess
import numpy as np
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rclpy.duration import Duration
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer
ROOT = Path(__file__).resolve().parents[5]
ARCH = ROOT/'docs/status/evidence/g8_snapshot_cache_repair/20261120/claude_eval/coverage1'
OUT = Path(__file__).parent

def sha(data): return hashlib.sha256(data).hexdigest()
def decode(data, name): return deserialize_message(data, get_message(name))
def stamp(msg): return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec

def main():
    bags = sorted((ARCH/'sensor_window').glob('*.db3'))
    receipts=[]; identities=[]; counters=collections.Counter()
    for path in bags:
        identities.append(dict(path=str(path.relative_to(ROOT)),sha256=sha(path.read_bytes())))
        db=sqlite3.connect('file:'+str(path)+'?mode=ro',uri=True)
        ids=[i for i,n,t in db.execute('select id,name,type from topics') if t=='uld_occ_observer/msg/UpdateReceipt']
        for tid in ids:
            for timestamp,data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tid,)):
                m=decode(data,'uld_occ_observer/msg/UpdateReceipt')
                row=dict(sensor_id=m.sensor_id,status=m.status,free_keys=m.free_keys,hit_keys=m.hit_keys,
                    changed_keys=m.changed_keys,occupancy_changed_keys=m.occupancy_changed_keys,
                    map_revision=m.identity.map_revision,observed_revision=m.identity.observed_revision,
                    input_stamp_ns=m.input_stamp_ns,raw_points=m.raw_points,accepted_points=m.accepted_points,
                    geometry_hash=m.identity.geometry_hash,config_digest=m.identity.config_digest,
                    receipt_sha256=sha(data),bag=path.name,bag_timestamp=timestamp)
                receipts.append(row);counters[(m.sensor_id,m.status)]+=1
    integrated=[r for r in receipts if r['sensor_id']=='d555' and r['status']=='INTEGRATED']
    selected=[integrated[0],integrated[-1]]
    wanted={r['input_stamp_ns'] for r in selected}
    tf=Buffer(cache_time=Duration(seconds=1000));clouds={};tf_inputs=[]
    for path in bags:
        db=sqlite3.connect('file:'+str(path)+'?mode=ro',uri=True)
        for tid,name,typ in db.execute('select id,name,type from topics'):
            if name not in ('/tf','/tf_static','/luggage/observation/optical_points'):continue
            for timestamp,data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tid,)):
                msg=decode(data,typ)
                if name.startswith('/tf'):
                    for tr in msg.transforms:
                        (tf.set_transform_static if name=='/tf_static' else tf.set_transform)(tr,'archived_g8')
                    tf_inputs.append(sha(data))
                elif stamp(msg) in wanted:
                    clouds[stamp(msg)]=(msg,dict(topic=name,stamp_ns=stamp(msg),cdr_sha256=sha(data),bag=path.name))
    replays=[]
    cfg=next((ARCH/'runtime/map_owner').glob('*/observer.yaml'))
    geo=cfg.with_name('geometry.yaml')
    for n,row in enumerate(selected):
        msg,identity=clouds[row['input_stamp_ns']]
        tr=tf.lookup_transform('container_link',msg.header.frame_id,Time(nanoseconds=stamp(msg)))
        q=tr.transform.rotation;x,y,z,w=q.x,q.y,q.z,q.w
        rot=[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]
        trans=tr.transform.translation;translation=[trans.x,trans.y,trans.z]
        fields={f.name:f for f in msg.fields}
        assert not msg.is_bigendian and all(fields[k].datatype == 7 and fields[k].count == 1 for k in ('x','y','z'))
        dtype=np.dtype({'names':['x','y','z'],'formats':['<f4']*3,'offsets':[fields[k].offset for k in ('x','y','z')],'itemsize':msg.point_step})
        cloud=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.row_step,msg.point_step))
        points=np.stack([cloud[k].ravel() for k in ('x','y','z')],axis=-1)
        assert np.isfinite(points).all()
        base=dict(op='integrate',sensor_id='d555',observation_id=str(stamp(msg)),optical_frame=msg.header.frame_id,
            clock_domain='ros',geometry_hash=row['geometry_hash'],epoch=1,stamp_ns=stamp(msg),
            transform=dict(stamp_ns=stamp(msg),rotation=rot,translation=translation),points_m=points.tolist())
        # Same actual producer, same points: independently move optical origin into
        # the interior as a positive control for counting behavior only.
        center_control=dict(base,observation_id='synthetic_interior_origin',stamp_ns=stamp(msg)+1,
            transform=dict(stamp_ns=stamp(msg)+1,rotation=rot,translation=[0,0,1]))
        command=OUT/f'optical_replay_{n}.json';response=OUT/f'optical_replay_{n}_response.yaml'
        command.write_text(json.dumps([base,center_control]))
        argv=[str(ROOT/'install-production/uld_occ_observer/lib/uld_occ_observer/observer_cli'),'--geometry',str(geo),'--config',str(cfg),'--commands',str(command),'--out',str(response)]
        result=subprocess.run(argv,capture_output=True,text=True)
        import yaml
        output=yaml.safe_load(response.read_text())
        assert result.returncode == 0
        assert output[0]['config_digest'] == row['config_digest']
        assert output[0]['status'] == row['status']
        assert all(output[0][k] == row[k] for k in ('raw_points','accepted_points','free_keys','hit_keys','changed_keys'))
        assert output[1]['free_keys'] > 0 and output[1]['changed_keys'] > 0
        replays.append(dict(receipt=row,cloud=identity,frame_id=msg.header.frame_id,
            transform_translation=translation,transform_rotation=rot,command_sha256=sha(command.read_bytes()),
            argv=argv,exit_code=result.returncode,stdout=result.stdout,stderr=result.stderr,response=output))
    result=dict(schema='g8-optical-receipt-audit-v1',archive=str(ARCH.relative_to(ROOT)),
        bags=identities,receipt_groups={':'.join(k):v for k,v in counters.items()},
        optical_integrated=len(integrated),optical_with_any_nonzero_counter=sum(bool(r['free_keys']+r['hit_keys']+r['changed_keys']) for r in integrated),
        receipt_rows=receipts,tf_cdr_hashes=tf_inputs,replays=replays,
        config_sha256=sha(cfg.read_bytes()),geometry_sha256=sha(geo.read_bytes()),
        cli_sha256=sha(Path(replays[0]['argv'][0]).read_bytes()),
        audit_head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_sha256={str(p):sha((ROOT/p).read_bytes()) for p in map(Path,[
            'src/uld_occ_observer/src/observer.cpp','src/uld_occ_observer/src/occupancy_grid.cpp',
            'src/uld_occ_observer/src/ros_adapters.cpp','src/uld_occ_observer/src/observer_node.cpp',
            'src/uld_occ_observer/src/observation_terminal.cpp','src/uld_occ_observer/src/snapshot_wait_board.cpp',
            'scripts/production/lidar_evidence.py'])})
    (OUT/'receipt_audit.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('bags','receipt_rows','tf_cdr_hashes','replays')},indent=2))
    for r in replays:
        print('replay',r['receipt']['input_stamp_ns'],r['transform_translation'],[(v.get('status'),v.get('free_keys'),v.get('hit_keys'),v.get('changed_keys')) for v in r['response']])
if __name__=='__main__':main()
