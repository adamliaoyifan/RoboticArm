"""One installed whole-preparation replay against an immutable measured world.

Runs the production preparation callback, native local/IK/connection/checker
ports and recomputed frozen suction service. There is no Gazebo, actuator or
live map. Its output is offline evidence, never a live execution permit.
"""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
from workspace_layout import production_path
import subprocess
import sys
import threading
import time
import traceback
from types import SimpleNamespace

from connection_backend_replay import ROOT, LOG_LIMIT_BYTES, payload, stop, process_memory
from connection_model_resources import verify_resources
from preparation_replay_fixture import build_fixture, parameters, create_prepare_node
from preparation_replay_metrics import trace_metrics, boundary_metrics, memory_metrics, plan_metrics, process_affinities, decision_metrics, capture_failures
from preparation_replay_context import replay_ros_stamp_ns


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,required=True)
    parser.add_argument('--evidence',type=Path,required=True)
    parser.add_argument('--result-json',type=Path,help='Optional new final control-result file')
    parser.add_argument('--case',type=int,required=True)
    parser.add_argument('--seed',type=int,required=True)
    parser.add_argument('--backend',choices=('legacy','rrt_connect','lazy_prm','eit_star','eirm_star'),required=True)
    parser.add_argument('--pipeline-mode',choices=('reference','deduplicated','prefetched'),default='reference')
    parser.add_argument('--identity-reuse',action='store_true')
    parser.add_argument('--candidate-expansion',choices=('reference','demand'),default='reference')
    parser.add_argument('--contact-quality-reuse',action='store_true')
    parser.add_argument('--placement-policy',choices=['legacy','priority'],default='legacy')
    parser.add_argument('--prune-certified-layout-ties',action='store_true',
                        help='Opt in to complete certified eight-field layout tie pruning')
    parser.add_argument('--search-mode',choices=('legacy','shared','joint','batched','canonical'),
                        help='Explicit search organization override; otherwise frozen input profile')
    parser.add_argument('--cargo-inputs',type=Path,
                        help='Frozen derived authorities required only by canonical offline composition')
    parser.add_argument('--interface',choices=('v2','v3'),default='v2')
    parser.add_argument('--routing',choices=('ordered','aperture_mixture'),default='ordered')
    parser.add_argument('--reuse-graph',action='store_true')
    parser.add_argument('--direct-check',choices=('on','off'),default='off')
    parser.add_argument('--repair',choices=('on','off'),default='on')
    parser.add_argument('--session-max-bytes',type=int,help='Explicit search-session resource limit; must be positive')
    parser.add_argument('--domain',type=int,required=True)
    parser.add_argument('--cpus',type=int,nargs='+',required=True)
    parser.add_argument('--readiness-only',action='store_true',help='Non-scored wiring rehearsal; never runs preparation')
    parser.add_argument('--readiness-native-directory',type=Path,
                        help='Explicit diagnostic producer directory; requires readiness-only')
    args = parser.parse_args()
    if (args.search_mode == 'canonical') != (args.cargo_inputs is not None):
        parser.error('canonical mode requires derived cargo inputs; other modes retain original inputs')
    if (args.case<0 or args.seed not in range(10) or not 180<=args.domain<=225
            or len(set(args.cpus))!=len(args.cpus) or not set(args.cpus)<=os.sched_getaffinity(0)
            or args.readiness_native_directory and not args.readiness_only):
        parser.error('invalid case, seed, dedicated domain or CPU allowance')
    # Libraries may create native worker pools during import. Set the mask
    # first so every thread and later child inherits the same allowance.
    os.sched_setaffinity(0,args.cpus)
    import rclpy
    import yaml
    from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.serialization import serialize_message
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from ament_index_python.packages import get_package_share_directory
    from luggage_msgs.srv import (PrepareJointOperationV2,CheckOperationLocalPhaseV1,
        RefineSnapshotToolTargetV2,PlanSnapshotJointPathV2,PlanSnapshotJointPathV3,ValidateRouteV2)
    from luggage_perception.frozen_suction_service import register_frozen_suction_services
    from luggage_perception.ros_suction_domain import domain_to_message
    from luggage_planning.joint_operation.connection_configuration import ConnectionConfiguration
    from luggage_planning.joint_operation.contracts import OPERATION_JOINTS

    configuration = ConnectionConfiguration(backend=args.backend,interface=args.interface,
        random_seed=args.seed+1,direct_check=args.direct_check=='on',
        reuse_graph=args.reuse_graph,routing=args.routing)
    folder=args.inputs.resolve()
    if folder.is_file():
        folder=folder.parent
    raw=(folder/'manifest.json').read_bytes(); inputs=json.loads(raw)
    if not inputs['capture_complete'] or inputs['errors'] or args.case>=len(inputs['cases']):
        raise ValueError('COMPLETE_PREPARATION_INPUT_REQUIRED')
    verify_resources(inputs['model_resources'])
    evidence=args.evidence.resolve(); evidence.mkdir(parents=True,exist_ok=False)
    report=dict(schema='preparation-backend-replay-v1',command=sys.argv,
        revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        input_manifest_sha256=hashlib.sha256(raw).hexdigest(),case_index=args.case,seed_index=args.seed,
        backend=args.backend,configuration=configuration.prepare_parameters,repair=args.repair,
        cpu_allowance=sorted(os.sched_getaffinity(0)),domain=args.domain,
        scope='Installed full preparation against frozen measured inputs; no live map, perception or execution authority.',
        capture_complete=False,errors=[],processes=[],payload_inventory={},
        physical_closed_loop='not_evaluated',capacity='not_evaluated')
    source_folder=evidence/'tools';source_folder.mkdir()
    report['tool_sources']={}
    for name in ('preparation_backend_replay.py','preparation_replay_fixture.py',
                 'preparation_replay_context.py','connection_backend_replay.py',
                 'connection_model_resources.py','connection_replay_inputs.py','connection_replay_journal.py',
                 'preparation_replay_metrics.py','canonical_preparation_inputs.py'):
        data=Path(__file__).with_name(name).read_bytes()
        (source_folder/name).write_bytes(data)
        report['tool_sources'][name]=hashlib.sha256(data).hexdigest()
    from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
    consumer=Path(sys.modules[JointOperationPrepareNode.__module__].__file__).resolve()
    if not consumer.is_relative_to(production_path(ROOT, 'install')):
        raise RuntimeError('INSTALLED_PREPARATION_CONSUMER_REQUIRED')
    report['installed_prepare_consumer']=dict(path=str(consumer),sha256=hashlib.sha256(consumer.read_bytes()).hexdigest())
    report['environment']={name:os.environ.get(name) for name in
        ('ROS_DISTRO','RMW_IMPLEMENTATION','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS')}
    def write():
        (evidence/'manifest.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    def retain(name, value):
        data=gzip.compress(value,compresslevel=1,mtime=0)
        (evidence/name).write_bytes(data)
        report['payload_inventory'][name]=dict(sha256=hashlib.sha256(value).hexdigest(),
            stored_sha256=hashlib.sha256(data).hexdigest(),bytes=len(value),stored_bytes=len(data))
    began=time.monotonic();processes=[];logs=[];nodes=[];executor=None;spin=None;monitor=None
    monitoring=threading.Event();initialized=False
    write()
    try:
        fixture=build_fixture(folder,inputs,args.case,cargo_inputs=args.cargo_inputs)
        if args.cargo_inputs is not None:
            raw_cargo=args.cargo_inputs.read_bytes()
            retain('derived_cargo_inputs.json.gz',raw_cargo)
            report['derived_cargo_inputs_sha256']=hashlib.sha256(raw_cargo).hexdigest()
        fixed_ros_stamp_ns=replay_ros_stamp_ns(fixture['request'],fixture['context'].domain.stamp_ns)
        report['frozen_ros_clock_ns']=fixed_ros_stamp_ns
        report['clock_semantics']='Max recorded domain/start-joint stamp plus1ms; fixed ROS clock for immutable offline inputs, real monotonic search deadline.'
        report.update(request_id=fixture['request'].request_id,budget_s=fixture['request'].budget_s,
            measured_digests=dict(domain=fixture['context'].domain_sha256,
                policy=fixture['context'].policy_sha256,samples=fixture['context'].samples_sha256),
            original_retention_id=fixture['original_binding'].retention_id,
            frozen_map_source=fixture['snapshot'].source.record() if hasattr(fixture['snapshot'].source,'record')
                              else repr(fixture['snapshot'].source))
        common, prepare = parameters(folder,inputs,fixture,evidence,configuration,repair=args.repair=='on')
        prepare['pipeline_mode']=args.pipeline_mode
        prepare['placement_policy']=args.placement_policy
        prepare['search_identity_reuse']=args.identity_reuse
        prepare['candidate_expansion']=args.candidate_expansion
        prepare['contact_quality_reuse']=args.contact_quality_reuse
        # B0 predates this parameter. Keep its frozen OFF parameter set intact.
        if args.prune_certified_layout_ties:
            prepare['prune_certified_layout_ties']=True
        if args.search_mode is not None: prepare['search_mode']=args.search_mode
        if args.session_max_bytes is not None:
            if args.session_max_bytes < 1: raise ValueError('POSITIVE_SESSION_RESOURCE_LIMIT_REQUIRED')
            prepare['search_session_max_bytes']=args.session_max_bytes
        prepare['canonical_phase_geometry']=prepare['search_mode']=='canonical'
        policy={name:value for name,value in prepare.items()
            if name not in configuration.prepare_parameters
            and name not in ('evidence_dir','successful_path_cache_directory')}
        report['preparation_policy_sha256']=hashlib.sha256(
            json.dumps(policy,sort_keys=True,separators=(',',':')).encode()).hexdigest()
        report['search_profile']=dict(budget_s=fixture['request'].budget_s,
            prune_certified_layout_ties=args.prune_certified_layout_ties,
            candidate_limit=fixture['request'].candidate_limit,
            **{name:prepare[name] for name in ('search_mode','pipeline_mode','placement_policy','max_native_candidates',
                'max_branch_attempts','max_branch_attempts_per_candidate','placement_batch_size',
                'connection_max_edge_s','search_allowed_orientations','search_session_max_bytes',
                'search_identity_reuse','candidate_expansion','contact_quality_reuse')})

        kinematics=Path(get_package_share_directory('elfin_moveit_config'))/'config/kinematics.yaml'
        native=dict(common,robot_description_kinematics=yaml.safe_load(kinematics.read_text()))
        planning={'ompl.planner_configs.RRTConnectkConfigDefault.type':'geometric::RRTConnect',
                  'ompl.elfin_arm.planner_configs':['RRTConnectkConfigDefault']}
        entries={'grasp_local_check':native,'snapshot_joint_path':dict(native,**planning,**configuration.native_parameters),
                 'validate_route_v2':common,'joint_operation_prepare':prepare}
        class ParameterDumper(yaml.SafeDumper):
            def ignore_aliases(self, data):
                return True  # rcl_yaml_param_parser rejects YAML aliases.
        parameter_file=evidence/'parameters.yaml';parameter_file.write_text(yaml.dump(
            {name:{'ros__parameters':value} for name,value in entries.items()},Dumper=ParameterDumper))
        report['parameter_sha256']=hashlib.sha256(parameter_file.read_bytes()).hexdigest()
        report['kinematics']=dict(path=str(kinematics),sha256=hashlib.sha256(kinematics.read_bytes()).hexdigest())
        env=dict(os.environ,ROS_DOMAIN_ID=str(args.domain),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
        rclpy.init(domain_id=args.domain);initialized=True
        helper=Node('frozen_preparation_inputs',parameter_overrides=[Parameter(
            'frozen_suction_lifetime_s',value=float(fixture['launch']['perception_policy']['frozen_suction_lifetime_s']))])
        nodes.append(helper)
        required={
            '/joint_operation/check_local_phase':CheckOperationLocalPhaseV1,
            '/joint_operation/refine_snapshot_tool_target':RefineSnapshotToolTargetV2,
            '/joint_operation/plan_connection':PlanSnapshotJointPathV2,
            '/validate_route_v2':ValidateRouteV2}
        if args.interface=='v3':required['/joint_operation/plan_connection_v3']=PlanSnapshotJointPathV3
        probes=[helper.create_client(service,name) for name,service in required.items()]
        discovery=SingleThreadedExecutor();discovery.add_node(helper)
        discovery.spin_once(timeout_sec=1.);discovery.remove_node(helper);discovery.shutdown()
        if any(probe.service_is_ready() for probe in probes):
            raise RuntimeError('OFFLINE_PREPARATION_DOMAIN_OCCUPIED')
        handler=register_frozen_suction_services(helper,context_provider=lambda:fixture['context'],
            model_provider=lambda:fixture['context']._model)
        # Keep ownership alive until native calls and the prepare callback stop.
        helper.frozen_handler=handler
        prepare_node=create_prepare_node(fixture,prepare);nodes.append(prepare_node)
        publisher=helper.create_publisher(Clock,'/clock',10)
        fixed_clock=Clock();fixed_clock.clock.sec,fixed_clock.clock.nanosec=divmod(fixed_ros_stamp_ns,10**9)
        timer=helper.create_timer(.1,lambda:publisher.publish(fixed_clock))
        executor=MultiThreadedExecutor(num_threads=4)
        for node in nodes:executor.add_node(node)
        spin=threading.Thread(target=executor.spin,name='offline-preparation-ros',daemon=True);spin.start()
        for name in ('grasp_local_check_node','snapshot_joint_path_node','validate_route_node'):
            executable=(args.readiness_native_directory.resolve() if args.readiness_native_directory else
                        production_path(ROOT, 'install')/'luggage_planning/lib/luggage_planning')/name
            log=(evidence/(name+'.log')).open('wb');logs.append(log)
            process=subprocess.Popen(['/usr/bin/prlimit',f'--fsize={LOG_LIMIT_BYTES}','--',str(executable),
                '--ros-args','--params-file',str(parameter_file)],env=env,stdout=log,stderr=subprocess.STDOUT)
            processes.append(process);report['processes'].append(dict(name=name,pid=process.pid,
                executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),stopped=False))
        ready_limit=time.monotonic()+30.
        while time.monotonic()<ready_limit:
            if any(process.poll() is not None for process in processes):
                raise RuntimeError('NATIVE_PREPARATION_CONSUMER_EXITED')
            if all(probe.service_is_ready() for probe in probes) and prepare_node.get_clock().now().nanoseconds==fixed_ros_stamp_ns:
                break
            monitoring.wait(.05)
        else:raise RuntimeError('NATIVE_PREPARATION_READINESS_TIMEOUT')
        allowances=[process_affinities(pid) for pid in [os.getpid(),*[process.pid for process in processes]]]
        report['thread_cpu_allowances_at_readiness']=allowances
        if any([list(group) for group in row['unique_allowances']] != [sorted(args.cpus)] for row in allowances):
            raise RuntimeError('REPLAY_THREAD_CPU_ALLOWANCE_MISMATCH')
        prepare_node._domain(domain_to_message(fixture['context'].domain))
        joints=JointState(name=list(OPERATION_JOINTS),position=list(fixture['request'].start_joints))
        joints.header.stamp.sec,joints.header.stamp.nanosec=divmod(fixture['request'].robot_state_stamp_ns,10**9)
        prepare_node._joints(joints)
        retain('prepare_request.cdr.gz',serialize_message(fixture['request']))
        report['readiness_wall_s']=time.monotonic()-began;write()
        def memory_monitor():
            with (evidence/'memory.jsonl').open('x') as stream:
                while not monitoring.is_set():
                    stream.write(json.dumps(dict(monotonic_ns=time.monotonic_ns(),
                        host=process_memory(SimpleNamespace(pid=os.getpid())),
                        native=[process_memory(process) for process in processes]))+'\n');stream.flush()
                    monitoring.wait(5.)
        monitor=threading.Thread(target=memory_monitor,name='offline-preparation-memory',daemon=True);monitor.start()
        if args.readiness_only:
            report.update(reason='FROZEN_NATIVE_WIRING_READY',preparation='not_evaluated',
                          diagnostic=True)
        else:
            prepared_at=time.monotonic()
            response=prepare_node._prepare(fixture['request'],PrepareJointOperationV2.Response())
            report['prepare_callback_wall_s']=time.monotonic()-prepared_at
            retain('prepare_response.cdr.gz',serialize_message(response))
            trace=json.loads(response.trace_json)
            incumbents=[row for row in trace if isinstance(row,list) and row and row[0]=='incumbent']
            report['capture_failures']=capture_failures(trace)
            report['timings']=trace_metrics(trace)
            report['decision_metrics']=decision_metrics(trace,response.plan if response.success else None)
            if response.success:
                if not response.plan.certificate_id or not response.plan.plan_digest:
                    raise RuntimeError('SUCCESS_MISSING_CURRENT_OPERATION_CERTIFICATE')
                report['plan_metrics']=plan_metrics(response.plan)
            report.update(success=response.success,reason=response.reason,elapsed_s=response.elapsed_s,
                first_certificate_s=incumbents[0][-1]-prepared_at if incumbents else None,
                incumbent_count=len(incumbents),candidate_id=response.plan.candidate_id,
                plan_id=response.plan.plan_id if hasattr(response.plan,'plan_id') else None,
                native_certification='complete production port' if response.success else 'no executable plan')
        report['capture_complete']=not report.get('capture_failures')
        if not report['capture_complete']:
            report['errors'].append('CAPTURE_INCOMPLETE: admission replay budget exhausted')
    except Exception as error:
        report['errors'].append(type(error).__name__+': '+str(error))
        (evidence/'failure.log').write_text(traceback.format_exc())
    finally:
        from planning_capture_integrity import verify_capture
        integrity = verify_capture(evidence, report['payload_inventory'])
        report.update(integrity)
        if integrity['raw_sha_errors']:
            report['capture_complete'] = False
            report['errors'].append('DURABLE_CAPTURE_INTEGRITY_FAILED')
        monitoring.set()
        if monitor:monitor.join(timeout=6.)
        for process,row in zip(processes,report['processes']):
            stop(process);row.update(stopped=process.poll() is not None,exit_code=process.returncode)
        for log in logs:log.close()
        if executor:executor.shutdown(timeout_sec=5.)
        if spin:spin.join(timeout=6.)
        for node in reversed(nodes):node.destroy_node()
        if initialized:rclpy.shutdown()
        report['boundary_metrics']=boundary_metrics(evidence/'prepare')
        report['memory_metrics']=memory_metrics(evidence/'memory.jsonl')
        report['total_wall_s']=time.monotonic()-began
        report['capture_verdict']='PASS' if report['capture_complete'] else 'FAIL'
        report['readiness_verdict']=('PASS' if report['capture_complete'] else 'FAIL') if args.readiness_only else None
        write()
        if args.result_json:
            with args.result_json.open('x') as stream:stream.write(json.dumps(report,indent=2)+'\n')
    print(json.dumps({key:report.get(key) for key in ('capture_complete','success','reason','errors','first_certificate_s','total_wall_s')}))
    return 0 if report['capture_complete'] else 1


if __name__=='__main__':
    raise SystemExit(main())
