"""Construct actual diagnostic nodes and exercise their registered raw callbacks."""
import gzip
import hashlib
import importlib.util
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

from test_joint_operation_observer import configuration


@pytest.mark.parametrize('authorized,three_box',[(True,False),(True,True),(False,False)])
def test_each_authorized_mode_records_selected_inputs_and_readiness_does_not(tmp_path,monkeypatch,authorized,three_box):
    path = Path(os.environ.get('ELFIN_TEST_OPERATION_DRIVER_SCRIPT',
        Path(__file__).parents[1]/'scripts/joint_operation_sim_driver.py'))
    if os.environ.get('ELFIN_TEST_OPERATION_DRIVER_SCRIPT'):
        assert '/install-production/' in str(path.resolve())
    spec = importlib.util.spec_from_file_location('capture_driver_constructor',path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    _, geometry, config = configuration(tmp_path)
    scene = Path(__file__).parents[2]/'luggage_description/config/scene_tf_deploy_update.yaml'
    (tmp_path/'launch.json').write_text(json.dumps(dict(
        map_owner=dict(backend='observer', resolution_m=.1,
                       geometry_file=str(geometry), config_file=str(config)),
        resolved=dict(scene_tf_config=str(scene)),
        scene_revision=hashlib.sha256(scene.read_bytes()).hexdigest())))
    subscriptions = []
    original = Node.create_subscription
    def subscribe(self,kind,topic,callback,*args,**kwargs):
        subscriptions.append((topic,callback))
        return original(self,kind,topic,callback,*args,**kwargs)
    monkeypatch.setattr(Node,'create_subscription',subscribe)
    monkeypatch.delenv('ELFIN_SIM_PICKUP_TRUTH', raising=False)
    args = SimpleNamespace(sim_engine='mujoco',evidence=tmp_path/'driver',run_dir=tmp_path,view_poses=None,
        start=authorized,three_box=three_box,failure_hold_s=0.,pickup_recovery_config=None)
    node = None
    rclpy.init(domain_id=178)
    try:
        node = module.OperationSimDriver(args)
        assert node.spawn.srv_name == '/pickup_box_spawner/spawn_next_box_v2'
        assert node.finalize.srv_name == '/pickup_box_spawner/finalize_current_box_v2'
        reliable_rgb = [sub for sub in node.subscriptions
                        if sub.topic_name == '/luggage/preprocessed/camera/color/image'
                        and sub.qos_profile.reliability == ReliabilityPolicy.RELIABLE]
        assert len(reliable_rgb) == int(authorized)
        assert (node.pickup_capture is not None) == authorized
        image = Image(height=1,width=2,encoding='16UC1',step=4,data=b'\x01\x00\x02\x00')
        image.header.stamp.sec = 17
        image.header.frame_id = 'measured_optical_frame'
        callbacks = [cb for topic,cb in subscriptions if topic=='/luggage/preprocessed/camera/depth/image']
        for callback in callbacks:
            callback(image)
        assert len(callbacks) == (2 if authorized else 1)
        if authorized:
            receipt = node.pickup_capture.write(tmp_path/'selected',17*10**9,
                required_topics=('/luggage/preprocessed/camera/depth/image',))
            assert receipt['selected_acquisition_complete']
            row = receipt['records'][0]
            raw = gzip.decompress((tmp_path/'selected'/row['file']).read_bytes())
            assert hashlib.sha256(raw).hexdigest() == row['sha256']
            assert deserialize_message(raw, Image) == image
            missing = node.pickup_capture.write(tmp_path/'missing-color', 17*10**9,
                required_topics=('/luggage/preprocessed/camera/color/image',))
            assert not missing['selected_acquisition_complete']
            node.pickup_capture_active = False
            color = Image()
            color.header.stamp.sec = 17
            for topic, callback in subscriptions:
                if topic == '/luggage/preprocessed/camera/color/image':
                    callback(color)
            late = json.loads((tmp_path/'missing-color/post_freeze.jsonl').read_text())
            assert late['reason'] == 'EXACT_CALLBACK_AFTER_FREEZE'
            assert not json.loads((tmp_path/'missing-color/manifest.json').read_text())['selected_acquisition_complete']
        else:
            assert not node.pickup_capture_active
            assert not (tmp_path/'selected').exists()
    finally:
        if node is not None:node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('early_operation',[False,True])
def test_native_executor_progresses_during_busy_capture_writer(tmp_path,monkeypatch,early_operation):
    """Actual driver callbacks and ROS arrays, no simulator or motion server."""
    import threading
    import time
    from rclpy.executors import MultiThreadedExecutor
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState, CameraInfo
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import TransformStamped
    from luggage_sim_runtime import observer_failure_capture as capture_module
    from test_operation_sim_driver import driver_module
    module=driver_module()
    _, geometry, config=configuration(tmp_path)
    scene=Path(__file__).parents[2]/'luggage_description/config/scene_tf_deploy_update.yaml'
    (tmp_path/'launch.json').write_text(json.dumps(dict(
        map_owner=dict(backend='observer',resolution_m=.1,geometry_file=str(geometry),config_file=str(config)),
        resolved=dict(scene_tf_config=str(scene)),scene_revision=hashlib.sha256(scene.read_bytes()).hexdigest())))
    args=SimpleNamespace(sim_engine='mujoco',evidence=tmp_path/'driver',run_dir=tmp_path,view_poses=None,
        start=False,three_box=False,failure_hold_s=2.,pickup_recovery_config=None)
    entered=threading.Event();release=threading.Event();compress=capture_module.gzip.compress
    def busy(*a,**kw):
        entered.set()
        assert release.wait(5.)
        return compress(*a,**kw)
    monkeypatch.setattr(capture_module.gzip,'compress',busy)
    node=publisher=executor=spin=feed=None
    rclpy.init(domain_id=179)
    try:
        node=module.OperationSimDriver(args)
        publisher=Node('capture_window_test_source')
        executor=MultiThreadedExecutor(num_threads=4)
        executor.add_node(node);executor.add_node(publisher)
        spin=threading.Thread(target=executor.spin,daemon=True);spin.start()
        kinds={'/clock':Clock,'/camera/color/image_raw':Image,'/camera/depth/image_raw':Image,
               '/camera/depth/camera_info':CameraInfo,'/joint_states':JointState,'/tf':TFMessage}
        camera_qos = {Image: QoSProfile(depth=5),
                      CameraInfo: QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)}
        pubs = {topic: publisher.create_publisher(kind, topic, camera_qos.get(kind, qos_profile_sensor_data))
                for topic, kind in kinds.items()}
        deadline=time.monotonic()+2.
        while any(pub.get_subscription_count()==0 for pub in pubs.values()):
            assert time.monotonic()<deadline
            time.sleep(.01)
        def publish(ns):
            for topic,pub in pubs.items():
                msg=kinds[topic]()
                if topic=='/clock':stamp=msg.clock
                elif topic=='/tf':
                    transform=TransformStamped();transform.child_frame_id='measured_camera'
                    msg.transforms=[transform];stamp=msg.transforms[0].header.stamp
                else:stamp=msg.header.stamp
                stamp.sec=ns//10**9;stamp.nanosec=ns%10**9
                if isinstance(msg,Image):
                    msg.height=1;msg.width=1;msg.step=2;msg.encoding='16UC1';msg.data=b'\x01\x00'
                pub.publish(msg)
        for _ in range(8):publish(0);time.sleep(.01)
        deadline=time.monotonic()+1.
        while not all(rows for rows in node.sensor_window_progress.stamps.values()):
            assert time.monotonic()<deadline
            publish(0);time.sleep(.01)
        if early_operation:
            node.trigger_operation_capture()
            assert node._operation_capture is not None
            assert node.failure_capture.folder.name=='observer_failure_terminal'
        node.failure_capture.trigger()
        assert entered.wait(1.)
        def feed_samples():
            for tenth in range(1,61):publish(tenth*100_000_000);time.sleep(.008)
        feed=threading.Thread(target=feed_samples,daemon=True);feed.start()
        result=node.hold_failure_capture()
        assert result['complete']
        assert result['end_ns']-result['start_ns']==5_000_000_000
        assert result['elapsed_wall_s']<2.
        assert node.clock_count>10
        assert node.failure_capture.worker.is_alive()
        assert not release.is_set()
        assert node.failure_capture.dropped==0
    finally:
        release.set()
        if feed is not None:feed.join(2.)
        if node is not None:node.close_captures()
        if executor is not None:executor.shutdown(timeout_sec=2.)
        if spin is not None:spin.join(2.)
        if publisher is not None:publisher.destroy_node()
        if node is not None:node.destroy_node()
        rclpy.shutdown()


def test_stepped_engine_failure_capture_uses_reliable_camera_qos_and_no_rgb_drops(tmp_path):
    """Stepped Newton/MuJoCo camera topics publish RELIABLE; BEST_EFFORT drops fragmented RGB."""
    import threading
    import time
    from rclpy.executors import MultiThreadedExecutor
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState, CameraInfo
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import TransformStamped
    from test_operation_sim_driver import driver_module

    module = driver_module()
    _, geometry, config = configuration(tmp_path)
    scene = Path(__file__).parents[2] / 'luggage_description/config/scene_tf_deploy_update.yaml'
    (tmp_path / 'launch.json').write_text(json.dumps(dict(
        map_owner=dict(backend='observer', resolution_m=.1,
                       geometry_file=str(geometry), config_file=str(config)),
        resolved=dict(scene_tf_config=str(scene)),
        scene_revision=hashlib.sha256(scene.read_bytes()).hexdigest())))
    args = SimpleNamespace(evidence=tmp_path / 'driver', run_dir=tmp_path, view_poses=None,
                           sim_engine='mujoco', start=False, three_box=False,
                           failure_hold_s=5., pickup_recovery_config=None)
    node = publisher = executor = spin = None
    rclpy.init(domain_id=180)
    try:
        node = module.OperationSimDriver(args)
        rgb_subs = [s for s in node.subscriptions if s.topic_name == '/camera/color/image_raw']
        depth_subs = [s for s in node.subscriptions if s.topic_name == '/camera/depth/image_raw']
        assert len(rgb_subs) == 1 and rgb_subs[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE
        assert len(depth_subs) == 1 and depth_subs[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE

        publisher = Node('capture_reliable_rgb_source')
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.add_node(publisher)
        spin = threading.Thread(target=executor.spin, daemon=True)
        spin.start()
        pubs = {
            '/clock': publisher.create_publisher(Clock, '/clock', qos_profile_sensor_data),
            '/camera/color/image_raw': publisher.create_publisher(Image, '/camera/color/image_raw', QoSProfile(depth=5)),
            '/camera/depth/image_raw': publisher.create_publisher(Image, '/camera/depth/image_raw', QoSProfile(depth=5)),
            '/camera/depth/camera_info': publisher.create_publisher(CameraInfo, '/camera/depth/camera_info',
                QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            '/joint_states': publisher.create_publisher(JointState, '/joint_states', qos_profile_sensor_data),
            '/tf': publisher.create_publisher(TFMessage, '/tf', qos_profile_sensor_data),
        }
        deadline = time.monotonic() + 3.
        while any(pub.get_subscription_count() == 0 for pub in pubs.values()):
            assert time.monotonic() < deadline
            time.sleep(.01)

        rgb_payload = bytes(640 * 360 * 3)
        depth_payload = bytes(640 * 360 * 2)
        for index in range(15):
            ns = 10_000_000_000 + index * 66_000_000
            sec, nsec = divmod(ns, 10**9)
            clk = Clock()
            clk.clock.sec, clk.clock.nanosec = sec, nsec
            pubs['/clock'].publish(clk)
            rgb = Image(height=360, width=640, encoding='rgb8', step=640 * 3, data=rgb_payload)
            rgb.header.stamp.sec, rgb.header.stamp.nanosec = sec, nsec
            pubs['/camera/color/image_raw'].publish(rgb)
            depth = Image(height=360, width=640, encoding='16UC1', step=640 * 2, data=depth_payload)
            depth.header.stamp.sec, depth.header.stamp.nanosec = sec, nsec
            pubs['/camera/depth/image_raw'].publish(depth)
            info = CameraInfo()
            info.header.stamp.sec, info.header.stamp.nanosec = sec, nsec
            pubs['/camera/depth/camera_info'].publish(info)
            js = JointState()
            js.header.stamp.sec, js.header.stamp.nanosec = sec, nsec
            pubs['/joint_states'].publish(js)
            tf_msg = TFMessage(transforms=[TransformStamped(child_frame_id='measured_camera')])
            tf_msg.transforms[0].header.stamp.sec, tf_msg.transforms[0].header.stamp.nanosec = sec, nsec
            pubs['/tf'].publish(tf_msg)
            time.sleep(0.03)
        deadline = time.monotonic() + 3.
        while len(node.sensor_window_progress.stamps['/camera/color/image_raw']) < 15 and time.monotonic() < deadline:
            time.sleep(.02)
        assert len(node.sensor_window_progress.stamps['/camera/color/image_raw']) == 15
        assert len(node.sensor_window_progress.stamps['/camera/depth/image_raw']) == 15
    finally:
        if node is not None:
            node.close_captures()
        if executor is not None:
            executor.shutdown(timeout_sec=2.)
        if spin is not None:
            spin.join(2.)
        if publisher is not None:
            publisher.destroy_node()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
