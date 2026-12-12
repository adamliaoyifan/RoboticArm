#!/usr/bin/python3
"""Run one isolated Newton session or explicitly replay recorded boundary effects."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import select
import shutil
import subprocess
import time

from luggage_planning.deploy.newton_ports import MapReceipt, NewtonSequence
from luggage_planning.deploy.ranker_launch import launch_ranker, ranker_binding


def encode(value):
    return json.dumps(value, allow_nan=False, sort_keys=True, separators=(',', ':')).encode()


def pinned(pointer):
    path = Path(pointer['path'])
    if not path.is_absolute() or not path.is_file() or path.stat().st_size > 256 * 1024**2:
        raise ValueError('LOCAL_PINNED_INPUT_REQUIRED')
    data = path.read_bytes()
    if sha256(data).hexdigest() != pointer['sha256']:
        raise ValueError('INPUT_DIGEST_MISMATCH:' + path.name)
    return data


def newton_executable():
    configured = os.environ.get('PACKING_NEWTON_BIN')
    if configured is None:
        configured = shutil.which('packing-newton') or ''
    path = Path(configured)
    if not path.is_absolute() or not path.is_file() or not os.access(path, os.X_OK):
        raise RuntimeError('PACKING_NEWTON_INSTALL_REQUIRED')
    return str(path)


class RecordedEffects:
    """Replay only. A recorded authorization or plan never reaches an execution port."""

    def __init__(self, binding):
        self.binding = binding
        self.requests = set()

    def cancelled(self):
        return False

    def prepare(self, arrival, current, request, deadline):
        self.row = row = json.loads(pinned(arrival['effects']))
        if row['arrival_id'] != arrival['arrival_id'] or row['position_ranking'] != self.binding:
            raise ValueError('RECORDED_ARRIVAL_OR_RANKER_MISMATCH')
        original = row['prepared']['request_id']
        if not original or original in self.requests:
            raise ValueError('RECORDED_REQUEST_REUSED')
        self.requests.add(original)
        return dict(row['prepared'], request_id=request)

    def execute(self, plan, deadline):
        result = self.row['executed']
        if self.row['prepared']['request_id'] != result['request_id']:
            raise ValueError('RECORDED_EXECUTION_ROUTE_MISMATCH')
        return dict(result, request_id=plan['request_id'])

    def observe(self, plan, result, deadline):
        if self.row['post_release_plan_digest'] != plan['plan_digest']:
            raise ValueError('RELEASE_OBSERVATION_MISMATCH')
        return MapReceipt(**self.row['observed']), self.row['published_cargo']

    def returned(self, plan, result, deadline):
        return self.row['returned_plan_digest'] == plan['plan_digest']

    def close(self):
        pass


class NewtonPorts:
    """Only read-only ROS services are reachable. Execution goes to a private child."""

    def __init__(self, scenario, out, binding):
        import rclpy
        from luggage_msgs.srv import PrepareJointOperationV2, CheckPreparedOperationV2
        from rcl_interfaces.srv import GetParameters
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from luggage_description.container_geometry import descriptor_from_scene_config
        from luggage_description.scene_tf_config_utils import load_scene_tf_config

        self.world = scenario['world']
        if (not re.fullmatch('[A-Za-z][A-Za-z0-9_]{0,62}', self.world)
                or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
                or not int(os.environ.get('ROS_DOMAIN_ID', '0'))):
            raise ValueError('ISOLATED_LOCAL_SIMULATION_DOMAIN_REQUIRED')
        self.scenario, self.out, self.binding = scenario, out, binding
        if descriptor_from_scene_config(load_scene_tf_config(scenario['scene']['path'])).geometry_hash != scenario['geometry_hash']:
            raise ValueError('SCENARIO_GEOMETRY_MISMATCH')
        self.process, self.seq, self.observer = None, 0, None
        self.context = Context()
        rclpy.init(context=self.context, args=[])
        self.node = rclpy.create_node('cell_' + self.world, context=self.context, use_global_arguments=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        ns = '/simulation/newton/' + self.world
        self.prepare_client = self.node.create_client(PrepareJointOperationV2, ns + '/joint_operation/prepare')
        self.check_client = self.node.create_client(CheckPreparedOperationV2, ns + '/joint_operation/check_prepared')
        self.parameters = self.node.create_client(GetParameters, ns + '/joint_operation_prepare/get_parameters')

    def cancelled(self):
        return not self.context.ok() or (self.out / 'cancel').exists()

    def _call(self, client, request, deadline, boundary=None, *, late_response=None):
        if not client.wait_for_service(timeout_sec=min(10., max(0., deadline - time.monotonic()))):
            raise RuntimeError('MISSING_NEWTON_SERVICE:' + client.srv_name)
        future = client.call_async(request)
        while not future.done():
            if self.cancelled() or time.monotonic() >= deadline:
                if late_response is None:
                    client.remove_pending_request(future)
                else:
                    future.add_done_callback(lambda f: late_response(f.result()))
                raise TimeoutError('NEWTON_SERVICE_INTERRUPTED:' + client.srv_name)
            self.executor.spin_once(timeout_sec=.05)
        return future.result()

    def prepare(self, arrival, current, request, deadline):
        from luggage_msgs.srv import PrepareJointOperationV2
        from rcl_interfaces.srv import GetParameters
        from rclpy.serialization import deserialize_message, serialize_message

        self.folder = self.out / request
        self.folder.mkdir()
        expected = dict(search_mode=self.scenario['search_mode'], position_ranker='native', policy_weights='')
        expected.update(self.binding)
        response = self._call(self.parameters, GetParameters.Request(names=list(expected)), deadline)
        if [item.string_value for item in response.values] != list(expected.values()):
            raise ValueError('PREPARE_RANKER_MISMATCH')
        req = deserialize_message(pinned(arrival['prepare']), PrepareJointOperationV2.Request)
        if ((req.expected_map_epoch, req.expected_map_revision) != (current.epoch, current.revision)
                or req.slots or req.geometry_hash != self.scenario['geometry_hash']):
            raise ValueError('OBSERVED_PREPARE_INPUT_MISMATCH')
        req.request_id = request
        self.request = req
        self.arrival = arrival
        (self.folder/'prepare.cdr').write_bytes(serialize_message(req))
        response = self._call(self.prepare_client, req, deadline)
        (self.folder/'prepared.cdr').write_bytes(serialize_message(response))
        if response.success is not True:
            raise RuntimeError('PREPARE_REFUSED:' + response.reason)
        from packing_release import ReleaseObserver, checked_plan, retained
        self.plan = plan = response.plan
        checked = self._check(plan, deadline, 'prepared_check.cdr')
        self.approved, source, self.frozen = checked_plan(req, plan, checked, plan.plan_digest)
        self.source = source
        if self.observer is None:
            self.observer = ReleaseObserver(self, pinned, deadline)
        cargo = retained(self.approved, self.observer.container)
        return dict(request_id=plan.request_id, plan_digest=plan.plan_digest, certificate_id=plan.certificate_id,
                    epoch=source.epoch, revision=source.map_revision, map_sha256=source.content_sha256,
                    cargo_id=cargo.geometry.object_id, cargo_digest=cargo.state_digest())

    def _check(self, plan, deadline, filename):
        from luggage_msgs.srv import CheckPreparedOperationV2
        from rclpy.serialization import serialize_message

        reply = self._call(self.check_client, CheckPreparedOperationV2.Request(plan=plan), deadline)
        (self.folder/filename).write_bytes(serialize_message(reply))
        if (reply.current is not True or not reply.map_source.bound or reply.map_source.producer != 'observer'
                or reply.map_source.map_revision != plan.map_revision
                or reply.frozen_observation.request_id != plan.request_id
                or reply.frozen_observation.observation_id != plan.observation_id):
            raise ValueError('ISSUED_PLAN_REFUSED:' + reply.reason)
        return reply

    def execute(self, plan, deadline):
        from packing_arm_reference import freeze
        from packing_release import checked_plan
        from packing_return import same_joints

        approved = self.approved
        if self.scenario['search_mode'] != 'canonical':
            raise ValueError('CANONICAL_RELEASE_OBSERVER_REQUIRED')
        if not same_joints(approved.start_joints, self.scenario['pickup_joints_rad']):
            raise ValueError('SIMULATION_START_POSE_MISMATCH')
        if not same_joints(approved.legs[-1].knots[-1].positions, self.scenario['pickup_joints_rad']):
            if self.arrival.get('authorize_return') is not True:
                raise ValueError('EXPLICIT_RETURN_AUTHORIZATION_REQUIRED')
            pinned(self.arrival['return_trajectory'])
        scene = self.scenario['scene']
        pinned(scene)
        geometry = json.loads(pinned(self.arrival['collision']))
        case = freeze(dict(production_approved=True, plan=asdict(approved),
                           certified_plan_digest=plan['plan_digest'], preset_release=False,
                           measured_attachment=asdict(approved.predicted_attachment),
                           obstacles=geometry['obstacles'], allowed_contacts=geometry['allowed_contacts']), scene['path'])
        path = self.folder/'arm.json'
        raw = encode(case)
        path.write_bytes(raw)
        again = self._check(self.plan, deadline, 'execute_check.cdr')
        confirmed = checked_plan(self.request, self.plan, again, plan['plan_digest'])
        if confirmed != (approved, self.source, self.frozen):
            raise ValueError('PLAN_NO_LONGER_CURRENT')
        result = self._dispatch('execute', path, raw, plan, deadline)
        if ([event['event'] for event in result['events']] != ['attached', 'released']
                or result['feedback'][-1]['phase'] != 'retreat'
                or not same_joints(result['feedback'][-1]['measured_rad'], approved.legs[-1].knots[-1].positions)):
            raise RuntimeError('CONTROL_RETREAT_UNCONFIRMED')
        return result

    def _dispatch(self, operation, path, raw, plan, deadline):
        if time.monotonic() >= deadline or self.cancelled():
            raise TimeoutError('NEWTON_EXECUTION_INTERRUPTED')
        if self.process is None:
            executable = newton_executable()
            self.log = (self.out/'newton.log').open('wb')
            env = {k: v for k, v in os.environ.items() if k in ('HOME', 'PATH', 'LANG', 'CUDA_VISIBLE_DEVICES')}
            self.process = subprocess.Popen([executable, 'cell', '--world', self.world], env=env,
                cwd=self.out, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log)
        self.seq += 1
        command = dict(op=operation, sequence=self.seq, world=self.world, case=str(path),
                       case_sha256=sha256(raw).hexdigest(), request_id=plan['request_id'],
                       plan_digest=plan['plan_digest'])
        prefix = '' if operation == 'execute' else 'return_'
        (self.folder/(operation + '_command.json')).write_bytes(encode(command))
        self.process.stdin.write(encode(command) + b'\n')
        self.process.stdin.flush()
        data = b''
        while not data.endswith(b'\n'):
            if self.cancelled() or time.monotonic() >= deadline:
                raise TimeoutError('NEWTON_EXECUTION_INTERRUPTED')
            if select.select([self.process.stdout], [], [], .05)[0]:
                block = os.read(self.process.stdout.fileno(), 16384)
                if not block or len(data) + len(block) > 16384:
                    raise RuntimeError('MALFORMED_CONTROL_REPLY')
                data += block
        (self.folder/(prefix + 'reply.json')).write_bytes(data)
        reply = json.loads(data)
        if any(reply.get(k) != command[k] for k in ('op', 'request_id', 'sequence', 'world')):
            raise RuntimeError('CONTROL_REPLY_MISMATCH')
        result_path = self.folder/(prefix + 'control.json')
        result = json.loads(pinned(dict(path=str(result_path), sha256=reply['sha256'])))
        if (result['world'] != self.world or result['ok'] is not True or result['stopped']
                or result['holding'] is not False or result['plan_digest'] != plan['plan_digest']
                or not result['feedback']):
            raise RuntimeError('CONTROL_REFUSED:' + result['reason'])
        return dict(result, request_id=reply['request_id'], terminal=True, control_sha256=reply['sha256'])

    def observe(self, plan, result, deadline):
        return self.observer.observe(self.approved, self.source, result, deadline)

    def returned(self, plan, result, deadline):
        from packing_return import certify_return, same_joints
        route = certify_return(self, self.approved, result, deadline, pinned)
        if route is None:
            return True
        path = self.folder/'return.json'
        raw = encode(route)
        path.write_bytes(raw)
        feedback = self._dispatch('return', path, raw, plan, deadline)
        return (feedback['route_digest'] == route['route_digest']
                and feedback['certificate_sha256'] == route['certificate_sha256']
                and len(feedback['feedback']) == len(route['sample_times_ns'])
                and all(row['phase'] == 'return' and row['holding'] is False for row in feedback['feedback'])
                and same_joints(feedback['feedback'][-1]['measured_rad'], route['pickup_joints_rad']))

    def close(self):
        if self.process is not None:
            try:
                self.process.stdin.close()
            except BrokenPipeError:
                pass
            try:
                self.process.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.log.close()
        self.executor.shutdown(timeout_sec=1.)
        self.node.destroy_node()
        self.context.try_shutdown()


def run(args):
    args.out.mkdir(parents=True, exist_ok=False)
    report = dict(status='STOPPED', mode='unresolved', completed=0)
    ports = session = None
    try:
        raw = args.scenario.read_bytes()
        (args.out/'scenario.json').write_bytes(raw)
        scenario = json.loads(raw)
        report.update(scenario_sha256=sha256(raw).hexdigest(), mode=scenario['mode'])
        if scenario['schema'] != 'newton-cell-v1' or not scenario['arrivals']:
            raise ValueError('INVALID_NEWTON_SCENARIO')
        pinned(scenario['scene'])
        selection = launch_ranker(dict(scene_tf_config=scenario['scene']['path'],
            operation_search_mode=scenario['search_mode'], operation_position_ranker=args.position_ranker,
            operation_policy_weights=args.policy_weights))
        binding = ranker_binding(selection)
        initial = MapReceipt(**scenario['initial_map'])
        report.update(initial_map=asdict(initial), position_ranking=binding)
        if scenario['mode'] == 'recorded-effects':
            ports = RecordedEffects(binding)
        elif scenario['mode'] == 'newton':
            ports = NewtonPorts(scenario, args.out.resolve(), binding)
        else:
            raise ValueError('UNKNOWN_CELL_MODE')
        with (args.out/'events.jsonl').open('xb') as stream:
            def record(row):
                stream.write(encode(row) + b'\n')
                stream.flush()
            session = NewtonSequence(initial, ports, record)
            for arrival in scenario['arrivals']:
                session.step(arrival)
        report['status'] = 'REPLAY_COMPLETE' if scenario['mode'] == 'recorded-effects' else 'NEWTON_COMPLETE'
    except Exception as error:
        report.update(reason=type(error).__name__ + ':' + str(error))
    finally:
        if session:
            report.update(ledger=session.ledger.report(), state=asdict(session.state),
                          completed=session.ledger.report()['loaded'])
        if ports:
            ports.close()
        (args.out/'result.json').write_bytes(encode(report))
    print(json.dumps({key: report.get(key) for key in ('status', 'mode', 'completed', 'reason')}))
    return 2 if report['status'] == 'STOPPED' else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--position-ranker', choices=['native', 'learned', 'hybrid'], default='native')
    parser.add_argument('--policy-weights', default='')
    return run(parser.parse_args())


if __name__ == '__main__':
    raise SystemExit(main())
