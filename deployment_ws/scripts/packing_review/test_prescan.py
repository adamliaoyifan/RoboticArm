"""Isolated service round trip with a synthetic cloud. Never use the robot domain."""
from contextlib import contextmanager
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import pytest


@pytest.mark.skipif(os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
                    os.environ.get('ROS_DOMAIN_ID') != '169', reason='requires isolated domain 169')
@pytest.mark.parametrize('interval_ms', [0, 15000])
def test_prescan_roundtrip(tmp_path, interval_ms):
    import rclpy
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header
    from uld_occ_observer.srv import GetValidity, GetSnapshot, ReadSurface, ReleaseSnapshot
    from luggage_mapping.configuration import owner_configuration
    from luggage_mapping.composition import self_mask_node_kwargs
    from luggage_mapping.prescan import load_bundle
    from luggage_description.container_geometry import descriptor_from_scene_config
    from luggage_description.scene_tf_config_utils import load_scene_tf_config
    from luggage_description.deploy_manifest import semantic_srdf_text
    from luggage_description.xacro_robot_with_scene_base import expand_and_patch
    from ament_index_python.packages import get_package_share_directory
    from packing_review.save_prescan import save, PREFIX

    root = Path(__file__).resolve().parents[3]
    scene = str(root/'src/luggage_description/config/scene_tf_site_20261210.yaml')
    g = descriptor_from_scene_config(load_scene_tf_config(scene))
    owner = owner_configuration(backend='observer', scene=scene, artifact_root=tmp_path,
        observer_config=str(root/'src/uld_occ_observer/config/observer.yaml'))
    description = Path(get_package_share_directory('luggage_description'))
    xml, _ = expand_and_patch(str(description/'urdf/elfin_s20_with_camera.urdf.xacro'),
                              config_path=scene, xacro_args=[])
    semantic = semantic_srdf_text((description/'config/S20_with_camera.srdf').read_text())
    bundle = tmp_path/'synthetic'
    cmd = [str(root/'install/uld_occ_observer/lib/uld_occ_observer/observer_node'), '--ros-args',
           '-p', 'geometry_file:='+owner.geometry_file, '-p', 'config_file:='+owner.observer_config_file]

    @contextmanager
    def observer(*extra):
        child = subprocess.Popen(cmd+list(extra), start_new_session=True)
        try:
            yield
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(8)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            assert child.returncode == 0
            time.sleep(.5)

    def call(name, service, req=None):
        client = node.create_client(service, PREFIX+'/'+name)
        try:
            assert client.wait_for_service(timeout_sec=8)
            f = client.call_async(req or service.Request())
            rclpy.spin_until_future_complete(node, f, timeout_sec=6)
            assert f.done(), name
            return f.result()
        finally:
            node.destroy_client(client)

    rclpy.init(args=[])
    node = rclpy.create_node('prescan_test')
    planner = rclpy.create_node('joint_operation_prepare')
    planner.declare_parameters('', [('robot_description', xml), ('robot_description_semantic', semantic),
        ('scene_tf_config', scene), ('observer_geometry_file', owner.geometry_file),
        ('observer_config_file', owner.observer_config_file)])
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(planner)
    frontend = rclpy.create_node('observer_self_mask')
    mask = self_mask_node_kwargs(use_sim_time=False, robot_description=xml,
        robot_description_semantic=semantic, structure_geometry_hash=g.geometry_hash)['parameters'][0]
    frontend.declare_parameters('', [(k, v) for k, v in mask.items() if k != 'use_sim_time'])
    executor.add_node(frontend)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        from tf2_ros import StaticTransformBroadcaster
        from geometry_msgs.msg import TransformStamped
        from sensor_msgs.msg import PointCloud2
        tf = TransformStamped(child_frame_id='livox_frame')
        tf.header.frame_id = 'container_link'
        tf.transform.rotation.w = 1.
        broadcaster = StaticTransformBroadcaster(node)
        broadcaster.sendTransform(tf)
        topic = '/luggage/observation/lidar_points'
        pub = node.create_publisher(PointCloud2, topic, 2)
        with observer('-p', 'input_mode:=subscription', '-p', 'lidar_cloud_topic:='+topic):
            assert call('get_validity', GetValidity).state == 'BUILDING'
            deadline = time.monotonic()+5
            while pub.get_subscription_count() != 1:
                assert time.monotonic() < deadline
                time.sleep(.05)
            pub.publish(create_cloud_xyz32(Header(frame_id='livox_frame',
                stamp=node.get_clock().now().to_msg()), [[.12, .1, 1.]]))
            while call('get_validity', GetValidity).state != 'VALID':
                assert time.monotonic() < deadline
                time.sleep(.05)
            meta = save(node, bundle)
            assert meta['schema'] == 'orin_prescan_v2'
            assert load_bundle(bundle, scene, meta['model_sha256'], owner=owner,
                               urdf=xml, self_mask=mask) == meta
            import runpy
            from launch import LaunchContext
            from launch_ros.utilities import evaluate_parameters
            from packing_review.report import archived_map
            import numpy as np
            path = Path(get_package_share_directory('luggage_orin_bringup'))/'launch/orin_mapping.launch.py'
            launch = runpy.run_path(str(path))
            ctx = LaunchContext()
            ctx.launch_configurations.update(scene_tf_config=scene, prescan=str(bundle), prescan_interval_ms=str(interval_ms),
                structure_calibration_file='', structure_sensor_mount_id='', cargo_map_resolution_m='',
                observer_config_file=owner.observer_config_file)
            action = launch['_map_nodes'](ctx)[0]
            params = evaluate_parameters(ctx, action._Node__parameters)[0]
            assert params['prescan_interval_ms'] == interval_ms
            assert params['initial_checkpoint_sha256'] == meta['checkpoint_sha256']
            assert params['initial_checkpoint'] == str(bundle/'map.checkpoint')
            identity, step, height = archived_map(bundle, Path(scene))
            assert identity == meta['identity'] and step == .01 and np.isfinite(height).sum() == 1
            dry = subprocess.run([root/'deployment_ws/scripts/acceptance.sh', 'local', '--dry-run',
                                  '--prescan', bundle, '--prescan-interval-ms', str(interval_ms)], capture_output=True, text=True)
            assert dry.returncode == 0 and 'prescan:='+str(bundle) in dry.stdout, dry.stderr
            with pytest.raises(ValueError):
                load_bundle(bundle, scene, 'wrong-model')
        initial = ['-p', 'initial_checkpoint:='+str(bundle/'map.checkpoint')]
        with observer(*initial, '-p', 'initial_checkpoint_sha256:='+meta['checkpoint_sha256'],
                      '-p', 'prescan_interval_ms:='+str(interval_ms), '-p', 'input_mode:=subscription', '-p', 'lidar_cloud_topic:='+topic):
            status = call('get_validity', GetValidity)
            assert (status.state, status.epoch) == ('BUILDING', 2)
            time.sleep(.5)
            assert pub.get_subscription_count() == 1
            pub.publish(create_cloud_xyz32(Header(frame_id='livox_frame',
                stamp=node.get_clock().now().to_msg()), [[-.12, .1, 1.]]))
            time.sleep(.5)
            status = call('get_validity', GetValidity)
            assert status.state == 'VALID' and status.reset_id == meta['checkpoint_sha256']
            from packing_review.operator_session import bind_prescan
            from types import SimpleNamespace
            from rcl_interfaces.srv import GetParameters
            def parameters(name, keys, deadline):
                result = call('uld_occ_observer/get_parameters', GetParameters, GetParameters.Request(names=keys))
                return [result.values[0].string_value, result.values[1].integer_value]
            ports = SimpleNamespace(launch=dict(scene_config=scene, model_sha256=meta['model_sha256']),
                parameters=parameters, identity=lambda deadline: ('new', meta['calibration_sha256'], status))
            session = SimpleNamespace(ports=ports, scan=SimpleNamespace(owner_id='new', epoch='2',
                baseline_observed_revision=0), args=SimpleNamespace(service_timeout_s=5), emit=lambda **kw: print(kw))
            assert bind_prescan(bundle, session) == interval_ms / 1000
            assert session.scan.baseline_observed_revision == meta['identity']['observed_revision']
            status.reset_id = 'other'
            with pytest.raises(ValueError):
                bind_prescan(bundle, session)
            assert status.observed_revision > meta['identity']['observed_revision']
            snap = call('get_snapshot', GetSnapshot, GetSnapshot.Request(expected_epoch=2, max_age_ms=5000))
            assert snap.status == 'OK', snap.status
            cursor, hits = 0, []
            while True:
                page = call('read_surface', ReadSurface, ReadSurface.Request(handle=snap.handle, cursor=cursor, limit=4096))
                assert page.status == 'OK', page.status
                hits.extend(x for x, occupied in zip(page.x, page.has_occupied) if occupied)
                if page.done:
                    break
                assert page.next_cursor > cursor
                cursor = page.next_cursor
            call('release_snapshot', ReleaseSnapshot, ReleaseSnapshot.Request(handle=snap.handle))
            print('E2 VALID occupied columns', hits)
            assert min(hits) < g.half_x/.01 < max(hits)
            # Exercise the real H2 transport on this same restored owner.
            import json
            from luggage_planning.deploy.manual_preview import PreviewPorts
            from luggage_description.runtime_identity import scene_revision_from_path
            launch_record = dict(entry='hardware_packing', startup_authorizes_motion=False,
                search_mode='canonical', map_owner=dict(backend='observer', geometry_file=owner.geometry_file,
                    config_file=owner.observer_config_file))
            (tmp_path/'launch.json').write_text(json.dumps(launch_record))
            reader = rclpy.executors.SingleThreadedExecutor()
            reader.add_node(node)
            try:
                preview = PreviewPorts(node, reader, SimpleNamespace(run_dir=tmp_path, max_age_ms=20000))
                start = time.monotonic()
                captured = preview.capture(SimpleNamespace(epoch='2', scene_revision=scene_revision_from_path(scene)),
                                           'prescan-test', start+10.)
                states = np.frombuffer(captured.volume.states, 'u1').reshape(captured.volume.dimensions_xyz[::-1])
                columns = np.where((states == 2).any(axis=(0,1)))[0].tolist()
                print('H2 capture seconds', time.monotonic()-start, states.shape, columns)
                assert captured.source.epoch == '2' and columns == sorted(hits)
                # Let the single-threaded reader process async lease releases between requests.
                for pending in preview.port._pending_releases:
                    reader.spin_until_future_complete(pending, timeout_sec=2)
                    assert pending.done() and pending.result().status == "OK"

                def new_return():
                    pub.publish(create_cloud_xyz32(Header(frame_id='livox_frame',
                        stamp=node.get_clock().now().to_msg()), [[.25, .1, 1.]]))
                timer = threading.Timer(.5, new_return)
                timer.start()
                try:
                    if interval_ms:
                        stable = preview.capture(SimpleNamespace(epoch='2', scene_revision=scene_revision_from_path(scene)),
                                                 'sampled-map', time.monotonic()+12.)
                        assert stable.source.map_revision == captured.source.map_revision
                        print('sampled source unchanged through capture')
                        time.sleep(max(0, interval_ms/1000 - (time.monotonic()-start)))
                        new_return()
                        time.sleep(.5)
                        assert not preview.port.current(stable.source, deadline=time.monotonic()+2.)
                        print("new return accepted after interval")
                    else:
                        with pytest.raises(ValueError, match='OBSERVER_SOURCE_CHANGED_DURING_CAPTURE'):
                            preview.capture(SimpleNamespace(epoch='2', scene_revision=scene_revision_from_path(scene)),
                                        'changed-map', time.monotonic()+12.)
                        print('changed map refused')
                finally:
                    timer.join()
            finally:
                reader.remove_node(node)
                reader.shutdown()
        bad = subprocess.run(cmd+initial+['-p', 'initial_checkpoint_sha256:=wrong'], timeout=8,
                             capture_output=True, text=True)
        assert bad.returncode and 'PRESCAN_DIGEST_MISMATCH' in bad.stdout+bad.stderr
        (bundle/'surface.npz').write_bytes(b'bad')
        with pytest.raises(ValueError):
            load_bundle(bundle, scene)
    finally:
        executor.shutdown()
        thread.join(2)
        frontend.destroy_node()
        planner.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
