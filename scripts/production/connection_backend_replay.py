"""Replay frozen real connection calls against installed, explicit backends.

No Gazebo or motion consumers. Each seed/backend/model gets a fresh process;
backend order rotates by seed. Every attempt is retained, including transport
failures. Independent native collision/FK checking is outside connector timing.
An incomplete class matrix remains diagnostic, never a full acceptance pass.
"""
import argparse
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
from workspace_layout import production_path
import signal
import platform
import subprocess
import sys
import time

from connection_replay_inputs import digest
from connection_model_resources import verify_resources
from connection_replay_journal import ReplayJournal

ROOT = Path(__file__).resolve().parents[2]
BACKENDS = ('legacy', 'rrt_connect', 'lazy_prm', 'eit_star', 'eirm_star')
LOG_LIMIT_BYTES = 8*1024**2


def payload(folder, relative):
    path = Path(relative)
    if path.is_absolute() or '..' in path.parts:
        raise ValueError('INVALID_FROZEN_PAYLOAD_PATH')
    raw = gzip.decompress((folder/path).read_bytes())
    if digest(raw) != path.name.split('.')[0]:
        raise ValueError('FROZEN_PAYLOAD_HASH_MISMATCH')
    return raw


def check_request(original, response):
    """Build independent collision/FK input from the exact returned rows."""
    from luggage_msgs.srv import ValidateRouteV2
    from luggage_msgs.msg import RouteLegV2
    from moveit_msgs.msg import PlanningScene
    from trajectory_msgs.msg import JointTrajectoryPoint
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS

    scene = deserialize_message(bytes(original.scene_cdr), PlanningScene)
    rows = [list(point.positions) for point in response.geometric_path.points]
    leg = RouteLegV2(edge_id=original.request_id, edge_class='OFFLINE_CONNECTION',
        carrying=bool(scene.robot_state.attached_collision_objects),
        joint_names=list(response.geometric_path.joint_names), n_samples=len(rows))
    leg.knots.joint_names = leg.joint_names
    leg.sample_times_ns = [float(i*MAX_CERT_SAMPLE_DT_NS) for i in range(len(rows))]
    leg.sample_positions_flat = [value for row in rows for value in row]
    for index, row in enumerate(rows):
        knot = JointTrajectoryPoint(positions=row)
        knot.time_from_start.sec, knot.time_from_start.nanosec = divmod(
            index*MAX_CERT_SAMPLE_DT_NS, 10**9)
        leg.knots.points.append(knot)
    return ValidateRouteV2.Request(request_id=original.request_id,
        scene_revision=original.snapshot_id, route_digest=digest(serialize_message(leg)),
        scene_digest=original.scene_sha256, load_state_scenes=[scene],
        max_sample_dt_ns=float(MAX_CERT_SAMPLE_DT_NS), max_sample_step_m=0.,
        joint_velocity_limits=[0.]*6, joint_acceleration_limits=[0.]*6,
        distance_stride=max(1, len(rows)), budget_s=10., legs=[leg])


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10.)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=10.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5.)


def process_memory(process):
    try:
        fields = {}
        for line in Path(f'/proc/{process.pid}/status').read_text().splitlines():
            if line.startswith(('VmRSS:', 'VmHWM:')):
                key, value, unit = line.split()
                fields[key.rstrip(':')] = int(value)*1024
        return dict(pid=process.pid,monotonic_ns=time.monotonic_ns(),**fields)
    except FileNotFoundError:
        return dict(pid=process.pid,unavailable='PROCESS_EXITED')


def main():
    wall_started_ns=time.monotonic_ns()
    import rclpy
    import yaml
    from luggage_msgs.srv import PlanSnapshotJointPathV2 as Service, ValidateRouteV2
    from luggage_msgs.srv import PlanSnapshotJointPathV3
    from connection_replay_session import ReplaySession
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_planning.joint_operation.connection import validate_connection_response
    from luggage_planning.joint_operation.geometric_check import geometric_check_response

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', type=Path, required=True)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--backends', nargs='+', choices=BACKENDS, default=list(BACKENDS))
    parser.add_argument('--seeds', nargs='+', type=int, default=list(range(10)))
    parser.add_argument('--direct-check', choices=('on', 'off'), default='on')
    parser.add_argument('--session-mode',choices=('v2','cold','shared'),default='v2',
                        help='V3 cold/shared use the same fixed original request lifetime')
    parser.add_argument('--domain', type=int, default=174)
    parser.add_argument('--limit', type=int, help='Diagnostic rehearsal only; disqualifies acceptance')
    parser.add_argument('--disk-limit-gib', type=float, default=16.)
    parser.add_argument('--wall-budget-s',type=float,
                        help='Stop before dispatch when this run cannot grant a complete call allowance')
    args = parser.parse_args()
    if (any(seed < 0 or seed >= 2147483647 for seed in args.seeds)
            or len(set(args.seeds))!=len(args.seeds) or len(set(args.backends))!=len(args.backends)
            or args.wall_budget_s is not None and (not math.isfinite(args.wall_budget_s) or args.wall_budget_s<=0)
            or not 0 < args.disk_limit_gib <= 16 or args.limit is not None and args.limit < 1):
        parser.error('invalid seed, diagnostic limit or disk bound')
    if args.session_mode=='shared' and args.backends!=['lazy_prm']:
        parser.error('shared replay requires exactly the lazy_prm backend')
    folder = args.evidence.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    source = args.inputs.resolve()
    frozen_bytes = (source/'manifest.json').read_bytes()
    inputs = json.loads(frozen_bytes)
    if not inputs['capture_complete'] or inputs['errors']:
        raise ValueError('COMPLETE_FROZEN_INPUTS_REQUIRED')
    selected = [dict(item,frozen_index=index) for index,item in enumerate(inputs['selected'])
                if args.limit is None or index<args.limit]
    models = {item['model_sha256']: item for item in inputs['runs']}
    for model in models.values():
        if 'resources' not in model:
            raise ValueError('FROZEN_MODEL_RESOURCE_INVENTORY_REQUIRED')
        verify_resources(model['resources'])
    executable = production_path(ROOT, 'install')/'luggage_planning/lib/luggage_planning/snapshot_joint_path_node'
    validator = executable.with_name('validate_route_node')
    installed_sources = {}
    for function in (validate_connection_response,geometric_check_response):
        path=Path(sys.modules[function.__module__].__file__).resolve()
        if not path.is_relative_to(production_path(ROOT, 'install')):
            raise RuntimeError('INSTALLED_REPLAY_CONSUMER_REQUIRED:'+str(path))
        installed_sources[str(path)]=digest(path.read_bytes())
    report = dict(schema='connection-backend-replay-v1', input_manifest=str(source/'manifest.json'),
        input_manifest_sha256=digest(frozen_bytes), executable_sha256=digest(executable.read_bytes()),
        validator_sha256=digest(validator.read_bytes()), command=sys.argv,
        session_mode=args.session_mode, direct_check=args.direct_check,
        revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        dirty=subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).splitlines(),
        installed_consumer_hashes=installed_sources,
        tool_sha256=digest(Path(__file__).read_bytes()),
        expected_attempt_count=len(selected)*len(args.seeds)*len(args.backends),
        wall_budget_s=args.wall_budget_s,
        started_monotonic_ns=wall_started_ns,
        environment=dict(cpu_count=os.cpu_count(),affinity=sorted(os.sched_getaffinity(0)),
            platform=platform.platform(),load_average=os.getloadavg(),
            ros={key:os.environ.get(key) for key in ('ROS_DISTRO','RMW_IMPLEMENTATION','OMP_NUM_THREADS')}),
        diagnostic=bool(args.limit or not inputs['workload_complete'] or sorted(args.seeds)!=list(range(10))),
        workload_class_gates=inputs['class_gates'], attempts=[], processes=[], errors=[], payload_inventory=[],
        capture_complete=False, whole_plan_certification='not_evaluated',
        stage_timing='RPC wall includes transfer; native elapsed is nested, independent check separate')
    used_bytes = 0
    auxiliary_bytes = 0
    manifest_reserve = max(16*1024**2, len(selected)*len(args.seeds)*len(args.backends)*32768)
    limit_bytes = int(args.disk_limit_gib*1024**3)
    if manifest_reserve >= limit_bytes:
        raise ValueError('EVIDENCE_MANIFEST_RESOURCE_LIMIT')

    def reserve_journal(size):
        nonlocal auxiliary_bytes
        if used_bytes+auxiliary_bytes+manifest_reserve+size > limit_bytes:
            raise RuntimeError('EVIDENCE_JOURNAL_RESOURCE_LIMIT')
        auxiliary_bytes += size

    journal = ReplayJournal(folder, reserve_journal)

    def write(final=False):
        report['retained_cdr_bytes'] = used_bytes
        report['reserved_auxiliary_bytes'] = auxiliary_bytes+manifest_reserve
        if final:
            report['journal'] = journal.metrics()
            raw = (json.dumps(report, indent=2)+'\n').encode()
            if len(raw) > manifest_reserve:
                raise RuntimeError('EVIDENCE_MANIFEST_RESOURCE_LIMIT')
            (folder/'manifest.json').write_bytes(raw)
        else:
            journal.checkpoint(report)

    def retain(path, raw):
        nonlocal used_bytes
        data = gzip.compress(raw, mtime=0)
        if used_bytes + auxiliary_bytes + manifest_reserve + len(data) > limit_bytes:
            raise RuntimeError('EVIDENCE_RESOURCE_LIMIT')
        with path.open('xb') as stream:
            stream.write(data)
        used_bytes += len(data)
        report['payload_inventory'].append(dict(file=str(path.relative_to(folder)),
            sha256=digest(raw),stored_sha256=digest(data),bytes=len(raw),stored_bytes=len(data)))

    tool_directory=folder/'tools'
    tool_directory.mkdir()
    report['tool_sources']=[]
    for name in ('connection_backend_replay.py','connection_replay_inputs.py',
                 'connection_replay_session.py','connection_model_resources.py',
                 'connection_replay_journal.py'):
        path=Path(__file__).with_name(name);raw=path.read_bytes()
        if used_bytes+auxiliary_bytes+manifest_reserve+len(raw)>limit_bytes:
            raise RuntimeError('EVIDENCE_TOOL_SOURCE_RESOURCE_LIMIT')
        (tool_directory/name).write_bytes(raw)
        auxiliary_bytes+=len(raw)
        report['tool_sources'].append(dict(file='tools/'+name,sha256=digest(raw),source=str(path)))

    write(final=True)
    os.environ.update(ROS_LOCALHOST_ONLY='1')
    context = rclpy.context.Context()
    rclpy.init(context=context, domain_id=args.domain)
    node = rclpy.create_node('offline_connection_replay', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    transport = Service if args.session_mode=='v2' else PlanSnapshotJointPathV3
    client = node.create_client(transport, '/joint_operation/plan_connection'+
                              ('' if args.session_mode=='v2' else '_v3'))
    checker = node.create_client(ValidateRouteV2, '/validate_geometric_route_v2')

    def call(port, request, allowance):
        start = time.monotonic()
        future = port.call_async(request)
        executor.spin_until_future_complete(future, timeout_sec=allowance)
        if not future.done():
            port.remove_pending_request(future)
            raise RuntimeError('RPC_NO_TERMINAL_RESPONSE')
        return future.result(), time.monotonic()-start

    try:
        # Discovery must not attach to a pre-existing native consumer.
        executor.spin_once(timeout_sec=1.)
        if client.service_is_ready() or checker.service_is_ready():
            raise RuntimeError('OFFLINE_DOMAIN_OCCUPIED')
        for seed in args.seeds:
            rotated = args.backends[seed % len(args.backends):] + args.backends[:seed % len(args.backends)]
            for backend in rotated:
                for model_hash, model in models.items():
                    group = [item for item in selected if item['model_sha256'] == model_hash]
                    if not group:
                        continue
                    label = f'seed{seed}_{backend}_{model_hash[:12]}'
                    directory = folder/label
                    directory.mkdir()
                    urdf = payload(source, model['urdf']).decode()
                    srdf = payload(source, model['srdf']).decode()
                    if digest((urdf+srdf).encode()) != model_hash:
                        raise ValueError('FROZEN_MODEL_HASH_MISMATCH')
                    common = dict(robot_description=urdf, robot_description_semantic=srdf)
                    parameters = {'snapshot_joint_path': {'ros__parameters': dict(common,
                        connection_backend=backend, connection_direct_check=args.direct_check == 'on',
                        connection_random_seed=seed+1, joint_check_step_rad=.01,
                        max_checked_states=50000,
                        **{'ompl.planner_configs.RRTConnectkConfigDefault.type': 'geometric::RRTConnect',
                           'ompl.elfin_arm.planner_configs': ['RRTConnectkConfigDefault']})},
                        'validate_route_v2': {'ros__parameters': common}}
                    parameter_file = directory/'parameters.yaml'
                    parameter_bytes = yaml.safe_dump(parameters).encode()
                    reservation = len(parameter_bytes)+2*LOG_LIMIT_BYTES
                    if used_bytes+auxiliary_bytes+manifest_reserve+reservation > limit_bytes:
                        raise RuntimeError('EVIDENCE_RESOURCE_LIMIT')
                    auxiliary_bytes += reservation
                    parameter_file.write_bytes(parameter_bytes)
                    processes, logs, session = [], [], None
                    record = dict(label=label, seed_index=seed, backend=backend,
                                  model_sha256=model_hash, stopped=False, session_controls=[])
                    report['processes'].append(record)
                    began = time.monotonic()
                    try:
                        for binary in (executable, validator):
                            log = (directory/(binary.name+'.log')).open('wb')
                            logs.append(log)
                            # prlimit applies before exec, without a Python
                            # preexec callback in the multithreaded ROS host.
                            processes.append(subprocess.Popen(['/usr/bin/prlimit',
                                f'--fsize={LOG_LIMIT_BYTES}', '--', str(binary), '--ros-args', '--params-file',
                                str(parameter_file)], env=dict(os.environ, ROS_DOMAIN_ID=str(args.domain)),
                                stdout=log, stderr=subprocess.STDOUT))
                        if not client.wait_for_service(timeout_sec=20.) or not checker.wait_for_service(timeout_sec=20.):
                            raise RuntimeError('NATIVE_STARTUP_FAILED')
                        record['startup_wall_s'] = time.monotonic()-began
                        if args.session_mode!='v2':
                            session=ReplaySession(service=transport,client=client,call=call,retain=retain,
                                directory=directory,backend=backend,seed=seed+1,
                                direct_check=args.direct_check=='on',reuse_graph=args.session_mode=='shared',
                                records=record['session_controls'])
                        for index, item in enumerate(group):
                            if (args.wall_budget_s is not None and
                                    (time.monotonic_ns()-wall_started_ns)/1e9+item['budget_s']+15.>args.wall_budget_s):
                                raise RuntimeError('CAMPAIGN_WALL_BUDGET_INSUFFICIENT_FOR_NEXT_CALL')
                            entry = dict(label=label, index=index, seed_index=seed, backend=backend,
                                frozen_index=item['frozen_index'],
                                input_identity=item['input_identity'], category=item['category'],
                                scene_scope=('recorded_proposal_scene' if ':guide' in item['original_request_id']
                                             else 'recorded_query_scene'),
                                verification_scope='Recorded scene only; complete operation certification is required before execution.',
                                original_request_id=item['original_request_id'], original_success=item['original_success'],
                                budget_s=item['budget_s'], request=item['request'], terminal=False)
                            report['attempts'].append(entry)
                            write()
                            attempt_started=time.monotonic()
                            entry['backend_memory_before']=process_memory(processes[0])
                            raw = payload(source, item['request'])
                            query = deserialize_message(raw, Service.Request)
                            # Reuse original wire IDs and bytes; the new attempt
                            # identity is the containing process/seed/index.
                            wire=session.envelope(query,item) if session else query
                            if session:
                                retain(directory/f'{index:04d}_request_v3.cdr.gz',serialize_message(wire))
                            response, wall_s = call(client, wire, query.budget_s+15.)
                            retain(directory/f'{index:04d}_response.cdr.gz', serialize_message(response))
                            entry.update(terminal=True, success=response.success, complete=response.complete,
                                reason=response.reason, rpc_wall_s=wall_s, native_elapsed_s=response.elapsed_s,
                                checked_states=response.checked_states,
                                diagnostics=json.loads(response.diagnostics_json) if response.diagnostics_json else {})
                            if session:
                                entry.update(session_id=response.session_id,generation=response.generation,
                                    retained_bytes=response.retained_bytes,retained_paths=response.retained_paths,
                                    resource_exhausted=response.resource_exhausted,session_reason=response.session_reason)
                                session.validate(response)
                            if (entry['diagnostics'].get('backend')!=backend
                                    or entry['diagnostics'].get('random_seed')!=seed+1):
                                raise RuntimeError('NATIVE_BACKEND_PROCESS_IDENTITY_MISMATCH')
                            result = validate_connection_response(response, request_id=query.request_id,
                                snapshot_id=query.snapshot_id, model_sha256=query.model_sha256,
                                scene_sha256=query.scene_sha256, start=query.start_joints, goal=query.goal_joints)
                            if (result.success != response.success
                                    or not response.success and result.reason != response.reason):
                                raise RuntimeError('CONNECTION_RESPONSE_STRUCTURAL_REFUSAL:'+result.reason)
                            entry['connection_attempt_wall_s']=time.monotonic()-attempt_started
                            entry['backend_memory_after']=process_memory(processes[0])
                            if result.success:
                                checking_started=time.monotonic()
                                check = check_request(query, response)
                                retain(directory/f'{index:04d}_check_request.cdr.gz', serialize_message(check))
                                verdict, check_wall = call(checker, check, check.budget_s+15.)
                                retain(directory/f'{index:04d}_check_response.cdr.gz', serialize_message(verdict))
                                checked = geometric_check_response(verdict, check, model_hash)
                                entry.update(independent_check_valid=checked.valid,
                                             independent_check_reason=checked.reason, independent_check_wall_s=check_wall,
                                             independent_check_total_wall_s=time.monotonic()-checking_started,
                                             checker_memory=process_memory(processes[1]))
                                if not checked.valid:
                                    raise RuntimeError('INDEPENDENT_PATH_CHECK_REFUSED:'+checked.reason)
                            write()
                    finally:
                        try:
                            if session:
                                session.finish()
                        finally:
                            for process in processes:
                                stop(process)
                            for log in logs:
                                log.close()
                            record.update(stopped=all(p.poll() is not None for p in processes),
                                          exit_codes=[p.returncode for p in processes],
                                          process_total_wall_s=time.monotonic()-began)
                            write()
        if len(report['attempts'])!=report['expected_attempt_count']:
            raise RuntimeError('REPLAY_ATTEMPT_MATRIX_INCOMPLETE')
        report['capture_complete'] = True
    except Exception as error:
        report['errors'].append(type(error).__name__+': '+str(error))
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
        report['finished_monotonic_ns']=time.monotonic_ns()
        report['total_wall_s']=(report['finished_monotonic_ns']-wall_started_ns)/1e9
        finalization_started = time.monotonic()
        write(final=True)
        (folder/'completion.json').write_text(json.dumps(dict(
            final_manifest_write_wall_s=time.monotonic()-finalization_started,
            total_wall_including_final_manifest_s=(time.monotonic_ns()-wall_started_ns)/1e9,
            journal=journal.metrics()))+'\n')
    print(json.dumps(dict(attempts=len(report['attempts']), errors=report['errors'],
                         capture_complete=report['capture_complete'], diagnostic=report['diagnostic'])))
    return int(bool(report['errors']))


if __name__ == '__main__':
    raise SystemExit(main())
