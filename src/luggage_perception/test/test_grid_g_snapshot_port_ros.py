"""Actual G services -> shared snapshot reader -> reset refusal; no simulator."""
import json
import os
from pathlib import Path
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.serialization import serialize_message

from luggage_mapping.grid_g import GridGSnapshotPort
from luggage_mapping.grid_g_snapshot import GridGConfiguration
from luggage_perception.cargo_map_query_service import MapQueryService
from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind
from test_cargo_operation_source import case, observe, EPOCH


def test_actual_g_port_capture_refresh_and_reset_refusal(tmp_path):
    folder = Path(os.environ.get('G_PORT_NATIVE_EVIDENCE', tmp_path / 'port'))
    folder.mkdir(parents=True, exist_ok=False)
    context = Context(); rclpy.init(context=context)
    owner = Node('g_port_owner', context=context)
    reader = Node('g_port_reader', context=context)
    f = case(); f.clock.now = reader.get_clock().now().nanoseconds; observe(f)
    MapQueryService(owner, f.store, ReentrantCallbackGroup())
    executor = MultiThreadedExecutor(context=context, num_threads=2)
    executor.add_node(owner); executor.add_node(reader)
    worker = threading.Thread(target=executor.spin, daemon=True); worker.start()
    manifest = dict(capture_complete=False, worker_joined=False, rpc=[], cases=[],
        profile=dict(epoch=EPOCH, resolution_m=.1, inner_size=[.4,.4,.4],
            points_container=[[0.,0.,.15],[.1,0.,.15]], ray_origin_container=[.8,0.,.3]))
    counter = []
    lock = threading.Lock()
    def record(stage, message):
        with lock:
            i = len(counter); counter.append(stage)
        (folder/('%03d_%s.cdr' % (i,stage))).write_bytes(serialize_message(message))
    def call(client, request, deadline, stage, *, late_response=None):
        start = time.monotonic(); record(stage+'_request', request)
        assert client.wait_for_service(timeout_sec=max(0.,deadline-time.monotonic()))
        done = threading.Event(); future = client.call_async(request)
        future.add_done_callback(lambda _:done.set())
        if not done.wait(max(0.,deadline-time.monotonic())):
            if late_response:
                future.add_done_callback(lambda completed:late_response(completed.result()))
            raise TimeoutError(stage)
        result = future.result(); record(stage+'_response', result)
        manifest['rpc'].append(dict(stage=stage,status=result.meta.status,
            token=result.meta.snapshot_token,elapsed_s=time.monotonic()-start,deadline=deadline))
        return result
    config = GridGConfiguration.from_descriptor(f.store.mapper.geometry_descriptor, .1)
    port = GridGSnapshotPort(reader, config, call, max_age_ms=10000, recorder=record)
    try:
        snapshot = port.capture(scene_revision='scene', request_id='native-g-port',
            expected_epoch=EPOCH, expected_revision=None, deadline=time.monotonic()+10.)
        assert snapshot.source.producer == 'grid_g'
        assert snapshot.volume.states == bytes(f.store.mapper._grid)
        assert snapshot.volume.active == tuple(bool(v) for v in f.store.mapper._active)
        manifest['cases'].append(dict(name='capture', admitted=True,
            acquisition_stamp_ns=snapshot.source.last_integrated_stamp_ns,
            cells=len(snapshot.volume.states), active=sum(snapshot.volume.active)))
        f.clock.now = reader.get_clock().now().nanoseconds; observe(f, 'repeat')
        assert port.planning_current(snapshot, deadline=time.monotonic()+10.)
        assert snapshot.surface.record()['stamp_ns'] == snapshot.source.last_integrated_stamp_ns
        manifest['cases'].append(dict(name='repeated_content', retained=True))
        port._await_releases(time.monotonic()+5.)
        assert f.store.apply_update(MapUpdate(operation_id='reset', kind=UpdateKind.RESET)).accepted
        try:
            port.capture(scene_revision='scene', request_id='after-reset', expected_epoch=EPOCH,
                expected_revision=None, deadline=time.monotonic()+10.)
        except ValueError as error:
            manifest['cases'].append(dict(name='reset', admitted=False, reason=str(error)))
        else:
            raise AssertionError('reset source admitted')
        port._await_releases(time.monotonic()+5.)
        assert f.store._query_registry.resource_summary()['sessions'] == 0
        manifest['sessions'] = 0; manifest['capture_complete'] = True
    finally:
        executor.shutdown(timeout_sec=2.); worker.join(timeout=2.)
        manifest['worker_joined'] = not worker.is_alive()
        owner.destroy_node(); reader.destroy_node(); context.shutdown()
        (folder/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    assert manifest['worker_joined']
