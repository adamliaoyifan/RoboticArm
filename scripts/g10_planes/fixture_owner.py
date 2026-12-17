"""Isolated observer fixture. The synthetic readiness ray never enters the ULD."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
import rclpy
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from uld_occ_observer.srv import IntegrateObservation, GetValidity
from luggage_mapping.observer import ObserverConfiguration, ObserverSnapshotPort


@contextmanager
def restored(reference, output):
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '184':
        raise RuntimeError('isolated domain 184 required')
    prefix = '/g6_' + uuid.uuid4().hex
    exe = Path(get_package_prefix('uld_occ_observer'))/'lib/uld_occ_observer/observer_node'
    meta = json.loads((reference/'metadata.json').read_text())
    cfg = ObserverConfiguration.load(reference/'geometry.yaml', reference/'observer.yaml')
    parameters = dict(geometry_file=reference/'geometry.yaml', config_file=reference/'observer.yaml',
                      initial_checkpoint=reference/'map.checkpoint', initial_checkpoint_sha256=meta['checkpoint_sha256'])
    cmd = [str(exe), '--ros-args','-r','__ns:='+prefix]
    for name, value in parameters.items():
        cmd.extend(['-p',f'{name}:={value}'])
    (output/'launch.json').write_text(json.dumps(cmd))
    with (output/'owner.log').open('xb') as log:
        owner = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('reader',namespace=prefix)
    events=[]
    def call(client, request, deadline, stage, **kwargs):
        if not client.wait_for_service(timeout_sec=max(0., deadline-time.monotonic())):
            raise TimeoutError(stage+' discovery')
        start = time.monotonic()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=max(0.,deadline-start))
        if not future.done():
            raise TimeoutError(stage)
        answer = future.result()
        events.append(dict(stage=stage, ms=(time.monotonic()-start)*1000,
                           handle=getattr(answer,"handle",None), status=getattr(answer,'status',''), cursor=getattr(request,'cursor',None)))
        return answer
    def recorder(name, message):
        events.append(dict(stage=name,handle=getattr(message,'handle',None),status=getattr(message,'status',None)))
    try:
        validity=node.create_client(GetValidity,prefix+'/get_validity')
        integration=node.create_client(IntegrateObservation,prefix+'/integrate_observation')
        status=call(validity, GetValidity.Request(),time.monotonic()+12,'initial')
        assert (status.state,status.epoch)==('BUILDING',2),status
        assert integration.wait_for_service(timeout_sec=4)
        stamp=node.get_clock().now().to_msg()
        header=Header(stamp=stamp,frame_id='fixture_camera')
        req=IntegrateObservation.Request(sensor_id='synthetic_off_hull',observation_id='off-hull',
            epoch=2,geometry_hash=cfg.descriptor()['geometry_hash'],clock_domain='ros',
            cloud=create_cloud_xyz32(header,[[0.,0.,1.]]))
        req.uld_from_optical.header=Header(stamp=stamp,frame_id='container_link')
        req.uld_from_optical.child_frame_id=header.frame_id
        req.uld_from_optical.transform.translation.x=4.
        req.uld_from_optical.transform.rotation.w=1.
        receipt=call(integration, req,time.monotonic()+8,'fixture').receipt
        print(receipt,flush=True)
        assert (receipt.status,receipt.changed_keys,receipt.hit_keys,receipt.free_keys)==('INTEGRATED',0,0,0)
        assert receipt.identity.map_revision==1948
        status=call(validity, GetValidity.Request(),time.monotonic()+5,'after')
        assert status.state=='VALID',status
        port=ObserverSnapshotPort(node,configuration=cfg,call=call,prefix=prefix,recorder=recorder,
                                  static_environment=True)
        yield port, node, events, meta['checkpoint_sha256'][:32]
    finally:
        (output/'rpc.json').write_text(json.dumps(events,indent=2))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if owner.poll() is None:
            owner.send_signal(signal.SIGINT)
            try:
                owner.wait(timeout=10)
            except subprocess.TimeoutExpired:
                owner.terminate()
                owner.wait(timeout=5)
        (output/'exit.txt').write_text(str(owner.returncode))


def release(port, node):
    for future in tuple(port._pending_releases):
        rclpy.spin_until_future_complete(node,future,timeout_sec=4.)
        assert future.done() and future.result().status=='OK'
    # Response recording runs in separate executor callbacks. Several leases
    # may be released back-to-back during the latest-version check.
    for _ in range(len(port._pending_releases) + 1):
        rclpy.spin_once(node, timeout_sec=.02)
