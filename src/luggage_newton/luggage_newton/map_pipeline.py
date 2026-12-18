"""PR11 map pipeline run inside the Newton lidar publisher process.

`open_map` starts the production C++ acquisition front-end
(`observer_self_mask_node`) and the single OCC owner (`uld_occ_observer`)
as child processes of this process before step 1, so the operator's
process-group stop reaps them and `close` stops exactly the children we
registered. No hardware path is opened: both executables are plain ROS
nodes fed by our own /clock /tf /tf_static /joint_states /livox/lidar and
/vacuum/state publishers in the same domain (88, localhost-only).

Payload masking is NOT driven here. With `require_payload_mask_barrier`
the front-end starts PENDING and refuses whole clouds until the driver
sends its `/luggage/observation/set_payload_mask` transitions (PR09c
contract: NONE at startup, PENDING before physical attach effects,
ATTACHED with the measured conservative box). The map pipeline only
probes that service exists; it never sends a transition.

Extra needs not derivable from the evidence assets:
- scene_tf_config YAML (ULD geometry source for the owner descriptor),
  passed by the caller.
- /tf must carry container_link -> livox_frame stamped at each cloud
  acquisition stamp (the owner waits 0.1 s at the cloud stamp).
- /joint_states with header stamps and elfin_joint1..6 (settled check,
  FK deskew) and per-point nanosecond timestamps in /livox/lidar.
"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import threading
import time

PAYLOAD_MASK_SERVICE = '/luggage/observation/set_payload_mask'
OBSERVER_PREFIX = '/uld_occ_observer'


def node_command(prefix, package, executable, name, parameters, params_dir):
    import yaml
    params = Path(params_dir) / f'{name}.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
    return [str(Path(prefix) / 'lib' / package / executable),
            '--ros-args', '--params-file', str(params), '-r', '__node:=' + name], params


def stop_child(child):
    """Stop exactly one child we started; never another process."""
    if child.poll() is None:
        child.terminate()
        try:
            child.wait(timeout=10)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()


class MapPipeline:
    """Live receipts/validity/snapshot probes and diagnostics for PR11."""

    def __init__(self, output, children, arrival, owner):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from luggage_msgs.srv import SetObserverPayloadMask
        from uld_occ_observer.srv import (GetObservationStatus, GetSnapshot, GetValidity,
                                          ReadMeasuredTop)
        self.arrival, self.owner = arrival, owner
        self.children = children
        self.log = (Path(output) / 'map_pipeline.jsonl').open('x', buffering=1)
        self.event('open', arrival=arrival, geometry_file=owner.geometry_file,
                   config_file=owner.observer_config_file,
                   children={name: child.pid for name, child in children.items()})
        self.node = rclpy.create_node('newton_map_pipeline')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.spin = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin.start()
        # Readiness probe only; the driver sends every mask transition.
        self.mask_service = self.node.create_client(SetObserverPayloadMask, PAYLOAD_MASK_SERVICE)
        self.services = {name: self.node.create_client(srv, OBSERVER_PREFIX + '/' + name)
                         for name, srv in (('get_snapshot', GetSnapshot),
                                           ('get_validity', GetValidity),
                                           ('get_observation_status', GetObservationStatus),
                                           ('read_measured_top', ReadMeasuredTop))}
        self.lock = threading.Lock()
        self.receipts = []
        self.validity_rows = []
        self.statuses = {}
        from uld_occ_observer.msg import UpdateReceipt
        self.node.create_subscription(UpdateReceipt, OBSERVER_PREFIX + '/receipts',
            lambda msg: self._record('receipts', msg), QoSProfile(depth=1024))
        validity_qos = QoSProfile(depth=64,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
        from std_msgs.msg import String
        self.node.create_subscription(String, OBSERVER_PREFIX + '/validity',
            lambda msg: self._record('validity', msg), validity_qos)
        for topic in ('/luggage/observation/self_mask_status',
                      '/luggage/observation/lidar_status', OBSERVER_PREFIX + '/health'):
            self.node.create_subscription(String, topic,
                lambda msg, topic=topic: self._record('statuses', msg, key=topic), 10)

    def event(self, kind, **fields):
        self.log.write(json.dumps(dict(kind=kind, monotonic_ns=time.monotonic_ns(),
                                       **fields), allow_nan=False) + '\n')

    def _record(self, kind, msg, key=None):
        with self.lock:
            if kind == 'receipts':
                self.receipts.append(msg)
            elif kind == 'validity':
                self.validity_rows.append(msg)
            elif key is not None:
                self.statuses[key] = msg.data

    def _call(self, client, request, timeout_s=10.):
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise RuntimeError(f'map pipeline service absent: {client.srv_name}')
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            time.sleep(.005)
        if not future.done():
            raise RuntimeError(f'map pipeline service timeout: {client.srv_name}')
        if future.exception() is not None:
            raise future.exception()
        return future.result()

    def receipt(self, timeout_s=30.):
        """Next receipts row, distinguishing received from integrated (PR11)."""
        deadline = time.monotonic() + timeout_s
        seen = len(self.receipts)
        while time.monotonic() < deadline:
            with self.lock:
                if len(self.receipts) > seen:
                    msg = self.receipts[seen]
                    return dict(status=msg.status, sensor_id=msg.sensor_id,
                                observation_id=msg.observation_id,
                                input_stamp_ns=msg.input_stamp_ns,
                                epoch=msg.identity.epoch, map_revision=msg.identity.map_revision,
                                observed_revision=msg.identity.observed_revision,
                                accepted_points=msg.accepted_points, changed_keys=msg.changed_keys)
            time.sleep(.01)
        raise RuntimeError('no map receipt')

    def integrated(self, timeout_s=30.):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self.lock:
                for msg in reversed(self.receipts):
                    if msg.status == 'INTEGRATED':
                        return dict(observation_id=msg.observation_id,
                                    input_stamp_ns=msg.input_stamp_ns,
                                    epoch=msg.identity.epoch,
                                    map_revision=msg.identity.map_revision,
                                    observed_revision=msg.identity.observed_revision)
            time.sleep(.01)
        raise RuntimeError('no INTEGRATED map receipt')

    def validity(self):
        response = self._call(self.services['get_validity'], self.services['get_validity'].srv_type.Request())
        self.event('validity', state=response.state, epoch=response.epoch,
                   generation=response.generation, map_revision=response.map_revision,
                   reason=response.reason)
        return dict(state=response.state, epoch=response.epoch,
                    generation=response.generation, reason=response.reason,
                    map_revision=response.map_revision,
                    observed_revision=response.observed_revision,
                    last_integrated_stamp_ns=response.last_integrated_stamp_ns,
                    geometry_hash=response.geometry_hash,
                    config_digest=response.config_digest)

    def snapshot(self, epoch, expected_revision=0, exact_revision=False,
                 max_age_ms=0, allow_stale=False):
        request = self.services['get_snapshot'].srv_type.Request()
        request.expected_epoch, request.exact_revision = epoch, exact_revision
        request.expected_revision, request.max_age_ms = expected_revision, max_age_ms
        request.allow_stale = allow_stale
        response = self._call(self.services['get_snapshot'], request)
        self.event('snapshot', status=response.status, epoch=epoch,
                   identity_epoch=response.identity.epoch,
                   map_revision=response.identity.map_revision)
        return dict(status=response.status, handle=response.handle, age_ns=response.age_ns,
                    stale=response.stale,
                    identity=dict(epoch=response.identity.epoch,
                                  map_revision=response.identity.map_revision,
                                  observed_revision=response.identity.observed_revision,
                                  geometry_hash=response.identity.geometry_hash,
                                  config_digest=response.identity.config_digest))

    def read_measured_top(self, handle, limit=256):
        """Same-snapshot measured-top paging probe (PR11 measured_top rule)."""
        rows, cursor = [], 0
        while True:
            request = self.services['read_measured_top'].srv_type.Request()
            request.handle, request.cursor, request.limit = handle, cursor, limit
            response = self._call(self.services['read_measured_top'], request)
            if response.status != 'OK':
                self.event('measured_top', status=response.status, cursor=cursor)
                raise RuntimeError(f"measured top refused: {response.status}")
            rows.extend(zip(response.has_measured_top, response.measured_top_z))
            if response.done:
                return rows
            if response.next_cursor <= cursor:
                raise RuntimeError('measured top paging stalled')
            cursor = response.next_cursor

    def diagnostics(self):
        with self.lock:
            counts = {}
            for msg in self.receipts:
                counts[msg.status] = counts.get(msg.status, 0) + 1
            return dict(arrival=dict(self.arrival),
                        children={name: child.pid for name, child in self.children.items()},
                        receipts=counts, validity=self.validity_rows[-1].data if self.validity_rows else '',
                        statuses=dict(self.statuses))

    def close(self):
        try:
            self.event('close')
            self.executor.shutdown()
            self.node.destroy_node()
        finally:
            for name, child in self.children.items():
                stop_child(child)
                self.event('child_stopped', name=name)
            self.log.close()


@contextmanager
def open_map(output, assets, arrival, config):
    """Start the production front-end and one OCC owner beside this process.

    Children join our process group (no new session) and only our own
    Popen handles are stopped on exit. The caller passes the scene
    config; the driver owns every payload-mask transition after startup.
    """
    from .entity import Arrival
    checked = Arrival(**arrival)
    if (os.environ.get('ROS_DOMAIN_ID') != '88'
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
        raise RuntimeError('isolated simulation only')
    from ament_index_python.packages import get_package_prefix
    from luggage_sim_runtime.newton_operation_launch import floor_range_error_m
    from luggage_description.scene_tf_config_utils import load_scene_tf_config
    from luggage_sim_runtime.operation_launch import (
        operation_frontend, operation_owner, simulated_self_mask_error_bound)
    from luggage_mapping.composition import observer_node_kwargs
    output, assets = Path(output), Path(assets)
    scene = Path(config['scene_tf_config'])
    if not scene.is_file():
        raise ValueError(f'scene_tf_config unavailable: {scene}')
    from research.newton_scene.motion_replay import model_inputs
    root, _ = model_inputs(assets)
    urdf_text = (root / 'fk/scene.urdf').read_text()
    srdf_text = (root / 'fk/scene.srdf').read_text()
    owner = operation_owner(config, output, floor_range_error_m(urdf_text))
    frontend = operation_frontend(config, load_scene_tf_config(str(scene)), urdf_text, srdf_text,
                                  True, simulated_self_mask_error_bound(urdf_text))
    observer = observer_node_kwargs(owner, use_sim_time=True, sources=config['operation_o_sources'],
                                    lidar_frame=config['operation_lidar_frame'])

    def command(node):
        return node_command(get_package_prefix(node['package']), node['package'], node['executable'],
                            node['name'], node['parameters'][0], output)[0]

    front_argv, owner_argv = command(frontend), command(observer)
    children = {}
    try:
        children['owner'] = subprocess.Popen(owner_argv)
        children['frontend'] = subprocess.Popen(front_argv)
        pipeline = MapPipeline(output, children, vars(checked), owner)
    except BaseException:
        for child in children.values():
            stop_child(child)
        raise
    try:
        deadline = time.monotonic() + 60.
        for client in (pipeline.mask_service, *pipeline.services.values()):
            if not client.wait_for_service(timeout_sec=max(1., deadline - time.monotonic())):
                raise RuntimeError(f'map pipeline startup incomplete: {client.srv_name}')
        yield pipeline
    finally:
        pipeline.close()
