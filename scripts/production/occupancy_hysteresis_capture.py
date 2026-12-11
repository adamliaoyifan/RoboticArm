"""Freeze admitted real-bag masked clouds once, on an isolated offline ROS domain."""
import gzip
import json
import os
import shutil
import struct
import sys
from pathlib import Path
import numpy as np
import yaml
from rclpy.time import Time
from occupancy_hysteresis_replay import ROOT,OUT,module,cloud_arrays,write_json

def main(bag_name):
    os.environ.setdefault('ROS_DOMAIN_ID','162')
    old=module('dual_bag',ROOT/'docs/status/evidence/lidar_dual_gating/20261209/run_dual_bag.py')
    bag=Path('/home/adamliao/work/robotarm_bags/teleop_jerk')/bag_name
    work=OUT/bag_name
    work.mkdir(exist_ok=False)
    previous=Path('/tmp/lidar_dual_downloads')/bag_name/('both' if bag_name.endswith('5') else 'full')/'M0'
    for name in ('observer.yaml','self_mask.yaml','robot_state.yaml'):
        (work/name).write_text((previous/name).read_text().replace(str(previous),str(work)))
    shutil.copytree(previous/'map_owner',work/'map_owner')
    old.SCENE_TF=work/'scene_tf.yaml'
    shutil.copyfile('/home/adamliao/Downloads/scene_tf.yaml',old.SCENE_TF)
    observer=yaml.safe_load((work/'observer.yaml').read_text())['/**']['ros__parameters']
    config=Path(observer['config_file']);text=config.read_text()
    config.write_text(text+'cargo_support_z_max_m: 2.0\noccupancy_free_threshold: 0.5\n')
    old._patch(work/'self_mask.yaml',dict(lidar_veil_filter_enabled=False,lidar_ror_enabled=False,imu_tier1_enabled=False))
    old._patch(work/'observer.yaml',dict(lidar_free_ray_pullback_m=0.0,lidar_occupancy_free_threshold=.5))
    procs=[]
    node=None
    frames=[];pending={};seen=set()
    capture=gzip.open(work/'frames.bin.gz','wb',compresslevel=3)
    try:
        procs.append(old.replay_occ._start(work/'rsp.log',['ros2','run','robot_state_publisher','robot_state_publisher','--ros-args','--params-file',str(work/'robot_state.yaml')]))
        procs.append(old.replay_occ._start(work/'mask.log',[str(ROOT/'build-lidar-p0/luggage_perception/observer_self_mask_node'),'--ros-args','--params-file',str(work/'self_mask.yaml')]))
        procs.append(old.replay_occ._start(work/'observer.log',[str(ROOT/'build-lidar-p0/uld_occ_observer/observer_node'),'--ros-args','--params-file',str(work/'observer.yaml')]))
        old.rclpy.init();node=old.Player()
        def cloud_received(cloud):
            pending[cloud.header.stamp.sec*10**9+cloud.header.stamp.nanosec]=cloud
        node.create_subscription(old.base.PointCloud2,'/luggage/observation/lidar_points',cloud_received,old.qos_profile_sensor_data)
        def flush(_):
            for receipt in node.receipts:
                stamp=receipt.input_stamp_ns
                if receipt.status!='INTEGRATED' or stamp in seen or stamp not in pending:continue
                cloud=pending[stamp]
                if not node.tf_buffer.can_transform('container_link',cloud.header.frame_id,Time(nanoseconds=stamp)):continue
                tf=node.tf_buffer.lookup_transform('container_link',cloud.header.frame_id,Time(nanoseconds=stamp))
                origin,points,labels=cloud_arrays(cloud,tf)
                capture.write(struct.pack('<QQI',stamp,receipt.identity.map_revision,len(points)))
                capture.write(origin.astype('<f8').tobytes());capture.write(points.astype('<f8').tobytes());capture.write(labels.tobytes())
                frames.append(dict(stamp_ns=stamp,revision=receipt.identity.map_revision,points=len(points),hit_keys=receipt.hit_keys,free_keys=receipt.free_keys))
                seen.add(stamp);del pending[stamp]
        node.spin_for(2)
        for proc in procs:
            if proc.poll() is not None:raise RuntimeError(f'node exited: {proc.args}')
        published=old.play(node,bag,None,flush)
        node.spin_for(1);flush(None)
        integrated={r.input_stamp_ns for r in node.receipts if r.status=='INTEGRATED'}
        write_json(work/'capture.json',dict(summary=old.summarize(node),published=dict(published),frames=frames,
            missing_integrated_stamps=sorted(integrated-seen),peak_stamp_ns=old.PEAK_NS,source_bag=str(bag)))
        assert integrated==seen,(len(integrated),len(seen))
        print('CAPTURE_COMPLETE',bag_name,len(frames),flush=True)
    finally:
        capture.close()
        if node is not None:node.destroy_node();old.rclpy.shutdown()
        old.replay_occ._stop(procs)
if __name__=='__main__':main(sys.argv[1])
