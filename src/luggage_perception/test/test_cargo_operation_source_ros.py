"""Actual ROS service round trip for G source qualification and reset refusal."""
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

from luggage_mapping.source import map_source_from_message
from luggage_perception.cargo_map_query_service import MapQueryService
from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind
from test_cargo_operation_source import case, observe, qualified_request, srv


def test_actual_summary_qualifies_source_and_reset_refuses(tmp_path):
    folder = Path(os.environ.get('G_SNAPSHOT_NATIVE_EVIDENCE', tmp_path / 'snapshot'))
    folder.mkdir(parents=True, exist_ok=False)
    f = case(); observe(f)
    context = Context(); rclpy.init(context=context)
    owner = Node('g_source_owner', context=context)
    client_node = Node('g_source_client', context=context)
    MapQueryService(owner, f.store, ReentrantCallbackGroup())
    executor = MultiThreadedExecutor(context=context, num_threads=2)
    executor.add_node(owner); executor.add_node(client_node)
    worker = threading.Thread(target=executor.spin, daemon=True); worker.start()
    client = client_node.create_client(srv.GetCargoMapSummaryV2, '/cargo_map/get_summary_v2')
    manifest = dict(capture_complete=False, worker_joined=False, cases=[],
        profile=dict(epoch=f.store.epoch, resolution_m=.1, inner_size=[.4,.4,.4],
            observed_points_container=[[0.,0.,.15],[.1,0.,.15]],
            ray_origin_container=[.8,0.,.3], acquisition_stamp_ns=f.clock.now))
    def call(name):
        start = time.monotonic()
        request = qualified_request()
        (folder/(name+'_request.cdr')).write_bytes(serialize_message(request))
        done = threading.Event(); future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        assert done.wait(5.), 'typed source service result missing'
        result = future.result()
        (folder/(name+'_response.cdr')).write_bytes(serialize_message(result))
        manifest['cases'].append(dict(name=name, status=result.meta.status,
            source_bound=result.operation_source.bound, elapsed_s=time.monotonic()-start))
        return result
    try:
        assert client.wait_for_service(timeout_sec=5.)
        result = call('observed')
        assert result.meta.status == 'OK'
        source = map_source_from_message(result.operation_source)
        assert source.epoch == f.store.epoch and source.last_integrated_stamp_ns == f.clock.now
        manifest['original_source'] = {name:getattr(source,name) for name in source.__dataclass_fields__}
        assert f.store.apply_update(MapUpdate(operation_id='reset', kind=UpdateKind.RESET)).accepted
        rejected = call('reset')
        assert rejected.meta.reason == 'MAP_OPERATION_SOURCE_NOT_ADMITTED'
        assert not rejected.operation_source.bound
        assert f.store._query_registry.resource_summary()['sessions'] == 0
        manifest['capture_complete'] = True
    finally:
        executor.shutdown(timeout_sec=2.); worker.join(timeout=2.)
        manifest['worker_joined'] = not worker.is_alive()
        owner.destroy_node(); client_node.destroy_node(); context.shutdown()
        (folder/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    assert manifest['worker_joined']
