"""Live Humble observer, deterministic synthetic optical returns, no simulator."""
from contextlib import contextmanager
import hashlib
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import threading
import time

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointField
from uld_occ_observer import srv
import yaml

from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_mapping.observer import ObserverConfiguration, ObserverSnapshotPort
from luggage_mapping.snapshot import require_surface_volume_binding
from luggage_mapping.surface import ELEVATION_FIELDS, elevation_columns, freeze


def configuration(tmp_path, elevation):
    descriptor = cuboid_from_inner_size((1.5, 1.98, 1.48), floor_z=.53).descriptor()
    canonical = freeze(descriptor)
    geometry, config = tmp_path/'geometry.yaml', tmp_path/'config.yaml'
    geometry.write_text(yaml.safe_dump(dict(schema='uld_geometry_export_v1',
        descriptor_json=canonical.decode(), descriptor_sha256=hashlib.sha256(canonical).hexdigest())))
    config.write_text(yaml.safe_dump(dict(resolution_m=.02, depth_z_min_m=.01,
        depth_z_max_m=6., clock_domain='ros', elevation_stats=elevation)))
    return geometry, config


@pytest.mark.parametrize('bad', [True, {'enabled': 'nope'}, {'unknown': 0},
    {'history_scans': 0}, {'step_reset_m': -.1}, {'max_age_ms': 0}, {'consistency_band_m': -.1}])
def test_same_invalid_config_rejected_by_both_readers(tmp_path, bad):
    geometry, config = configuration(tmp_path, bad)
    with pytest.raises(ValueError, match='INVALID_ELEVATION_STATS'):
        ObserverConfiguration.load(geometry, config)
    commands = tmp_path/'commands.yaml'
    commands.write_text('[]')
    result = subprocess.run([os.environ['OBSERVER_CORE_CLI'], '--geometry', str(geometry),
        '--config', str(config), '--commands', str(commands), '--out', str(tmp_path/'out')],
        capture_output=True, text=True, timeout=10)
    assert result.returncode and ('INVALID_' in result.stderr or 'UNKNOWN_CONFIG_FIELD' in result.stderr)


@contextmanager
def owner(tmp_path, enabled):
    geometry, config = configuration(tmp_path, dict(enabled=enabled, history_scans=8))
    settings = ObserverConfiguration.load(geometry, config)
    exe = Path(get_package_prefix('uld_occ_observer'))/'lib/uld_occ_observer/observer_node'
    prefix = f'/elevation_{os.getpid()}_{int(enabled)}'
    process = subprocess.Popen([str(exe), '--ros-args', '-r', '__ns:='+prefix,
                                '-p', f'geometry_file:={geometry}', '-p', f'config_file:={config}'])
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('elevation_client', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    clients = {}

    def call(client, request, deadline, name, **kwargs):
        assert client.wait_for_service(timeout_sec=5), name
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        assert done.wait(max(0, deadline-time.monotonic())), name
        return future.result()

    def rpc(name, service, **kwargs):
        if name not in clients:
            clients[name] = node.create_client(service, prefix+'/'+name)
        return call(clients[name], service.Request(**kwargs), time.monotonic()+10, name)

    def integrate(n, heights, epoch=1, x=0.):
        request = srv.IntegrateObservation.Request(sensor_id='camera', observation_id=str(n),
            epoch=epoch, clock_domain='ros', geometry_hash=settings.descriptor()['geometry_hash'])
        cloud = request.cloud
        cloud.header.frame_id = 'camera'
        cloud.header.stamp = node.get_clock().now().to_msg()
        cloud.height, cloud.width = 1, len(heights)
        cloud.fields = [PointField(name=k, offset=i*8, datatype=PointField.FLOAT64, count=1)
                        for i, k in enumerate('xyz')]
        cloud.point_step, cloud.row_step = 24, len(heights)*24
        cloud.data = b''.join(struct.pack('<ddd', x, 0., 1.21-z) for z in heights)
        tf = request.uld_from_optical
        tf.header.stamp = cloud.header.stamp
        tf.header.frame_id, tf.child_frame_id = 'container_link', 'camera'
        tf.transform.translation.z = 1.21
        tf.transform.rotation.x, tf.transform.rotation.w = 1., 0.
        if 'input' not in clients:
            clients['input'] = node.create_client(srv.IntegrateObservation, prefix+'/integrate_observation')
        receipt = call(clients['input'], request, time.monotonic()+10, 'integrate').receipt
        assert receipt.status == 'INTEGRATED'
        assert receipt.identity.config_digest == settings.config_digest
        return receipt.identity

    try:
        port = ObserverSnapshotPort(node, configuration=settings, call=call, prefix=prefix,
                                    max_age_ms=30000, content_reuse=True)
        yield rpc, integrate, port
    finally:
        executor.shutdown()
        thread.join(timeout=5)
        node.destroy_node()
        rclpy.shutdown(context=context)
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise


def test_live_lease_cache_reset_and_resource_usage(tmp_path):
    count = 75*99
    center = 49*75 + 37
    with owner(tmp_path, False) as (rpc, integrate, _):
        baseline = rpc('get_resource_usage', srv.GetResourceUsage).store_tree_bytes
        integrate(1, [.53, .53])
        lease = rpc('get_snapshot', srv.GetSnapshot, expected_epoch=1, max_age_ms=30000)
        assert rpc('read_elevation_stats_v1', srv.ReadElevationStatsV1,
                   handle=lease.handle, limit=count).status == 'ELEVATION_STATS_DISABLED'
        control = rpc('read_measured_top', srv.ReadMeasuredTop, handle=lease.handle, limit=count)
        assert control.status == 'OK'
        rpc('release_snapshot', srv.ReleaseSnapshot, handle=lease.handle)

    with owner(tmp_path, True) as (rpc, integrate, port):
        def acquire(epoch=1):
            lease = rpc('get_snapshot', srv.GetSnapshot, expected_epoch=epoch, max_age_ms=30000)
            assert lease.status == 'OK'
            return lease

        def read(lease, cursor=0, limit=count):
            return rpc('read_elevation_stats_v1', srv.ReadElevationStatsV1,
                       handle=lease.handle, cursor=cursor, limit=limit)

        def capture():
            return port.capture(scene_revision='scene', request_id='test', expected_epoch='1',
                                expected_revision=None, deadline=time.monotonic()+15)

        live = rpc('get_resource_usage', srv.GetResourceUsage).store_tree_bytes - baseline
        assert live == (24+32)*count  # Packed stats and live column accumulators.
        integrate(1, [.53, .53])
        first = acquire()
        original = read(first)
        assert original.status == 'OK' and original.identity == first.identity
        assert original.validity == first.validity and original.scan_count[center] == 1
        assert original.mean_z_container[center] == pytest.approx(.53)
        usage = rpc('get_resource_usage', srv.GetResourceUsage)
        assert usage.surface_cache_bytes == 152 + 24*count + 65
        # Four numeric vectors, packed bool capacity and three non-SSO SHA strings.
        assert usage.inflight_response_bytes_peak == 24*count + (count+63)//64*8 + 3*65
        assert usage.inflight_response_bytes == 0
        print(f'live_bytes={live} cache_bytes={usage.surface_cache_bytes} '
              f'response_bytes={usage.inflight_response_bytes_peak}')
        measured = rpc('read_measured_top', srv.ReadMeasuredTop, handle=first.handle, limit=count)
        assert measured.status == 'OK' and measured.has_measured_top == control.has_measured_top
        assert measured.measured_top_z == control.measured_top_z
        assert read(first, limit=0).status == 'INVALID_SURFACE_PAGE'
        assert read(first, cursor=count+1).status == 'INVALID_SURFACE_PAGE'
        hits = [.78, .779, .78]
        integrate(2, hits)
        step = acquire()
        page = read(step, center, 1)
        assert page.next_cursor == center+1 and not page.done
        mean = sum(hits)/len(hits)
        assert page.scan_count[0] == 1 and page.mean_z_container[0] == pytest.approx(mean)
        assert read(first) == original
        for lease in (first, step):
            rpc('release_snapshot', srv.ReleaseSnapshot, handle=lease.handle)
            assert read(lease).status == 'INVALID_OR_EXPIRED_HANDLE'
        for n in range(3, 14):
            integrate(n, [.78])
        before = capture()
        integrate(14, [.784])
        after = capture()
        assert port.page_cache_hits == 1
        assert after.source.map_revision == before.source.map_revision
        assert after.source.observed_revision == before.source.observed_revision+1
        assert before.source.content_sha256 == after.source.content_sha256
        assert before.volume.elevation_evidence_digest != after.volume.elevation_evidence_digest
        require_surface_volume_binding(after.surface, after.volume)
        layer = after.surface.confirmation()['elevation_stats_v1']
        assert layer['support_valid'][center] and layer['scan_count'][center] == 8
        # Seven more scans fill the history, then five updates at weight 1/8.
        assert layer['mean_z_container'][center] == pytest.approx(.7805 + (mean-.78)/8*(7/8)**5)
        packed = elevation_columns(layer, count, .53, 2.01)
        assert hashlib.sha256(packed).hexdigest() == after.volume.elevation_evidence_digest
        arrays = [layer[field] for field in (*ELEVATION_FIELDS, 'support_valid')]
        scalars = {id(value): value for array in arrays for value in array}
        decoded = sum(map(sys.getsizeof, arrays)) + sum(map(sys.getsizeof, scalars.values()))
        print(f'python_packed_bytes={packed.nbytes} layer_json_bytes={len(freeze(layer))} '
              f'decoded_arrays_and_unique_scalars_bytes={decoded}')
        diagnostics = port.capture_diagnostics(expected_epoch='1', deadline=time.monotonic()+15)
        assert diagnostics['elevation_evidence_digest'] == after.volume.elevation_evidence_digest
        retained = acquire()
        for n in range(15, 26):
            integrate(n, [.49])
        cleared = acquire()
        assert not read(cleared).valid[center]
        assert read(retained).valid[center]
        assert rpc('reset_observation', srv.ResetObservation, expected_epoch=1,
                   reset_id='reset').epoch == 2
        assert read(retained).status == 'INVALID_OR_EXPIRED_HANDLE'
        integrate(26, [.78], epoch=2, x=.04)
        assert not read(acquire(2)).valid[center]
