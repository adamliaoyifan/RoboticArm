"""Expanded-budget offline postprocessing comparison. No execution clients or motion."""
import argparse,gzip,hashlib,json,os,shutil,subprocess,time
from dataclasses import replace
from pathlib import Path


def main():
    import yaml,rclpy,rclpy.executors
    from rclpy.serialization import deserialize_message as decode,serialize_message as encode
    from trajectory_msgs.msg import JointTrajectory
    from luggage_msgs.srv import ValidateRouteV2
    from ament_index_python.packages import get_package_prefix
    from luggage_planning.trajectory_postprocess.native_worker import FrozenPostprocessInput,NativePostprocessWorker
    from luggage_planning.joint_operation.certification import _wire_leg,_valid_response
    from luggage_planning.joint_operation.contracts import OperationLeg,JointKnot
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--cpus',required=True,help='Frozen logical CPUs, include both siblings of each physical core')
    parser.add_argument('--generation-budgets', type=float, nargs='+', default=[10.,30.,120.])
    parser.add_argument('--derivative-mode', choices=['finite_difference','contact_jacobian'], default='finite_difference')
    parser.add_argument('--robot-mesh-policy', choices=['exact','convex'], default='exact')
    parser.add_argument('--contact-manager', choices=['bullet','fcl'], default='bullet')
    parser.add_argument('--decomposition-manifest', default='')
    parser.add_argument('--drake-solver', choices=['snopt','ipopt'], default='snopt')
    parser.add_argument('--drake-minimum-samples', type=int, default=3)
    parser.add_argument('--drake-major-iterations', type=int, default=100)
    parser.add_argument('--drake-total-iterations', type=int, default=0)
    parser.add_argument('--trajopt-collision-mode', choices=['discrete','cast_continuous','discrete_continuous'], default='discrete')
    parser.add_argument('--trajopt-segment-length', type=float, default=.1)
    parser.add_argument('--exact-robot-links', nargs='*', default=[])
    parser.add_argument('--drake-refinement-rounds', type=int, default=0)
    parser.add_argument('--drake-collision-clearance', type=float, default=0.)
    parser.add_argument('--project-exact-anchors', action='store_true')
    parser.add_argument('--domain-base', type=int, default=57)
    args=parser.parse_args()
    from luggage_planning.trajectory_postprocess.optimizer_settings import OptimizerSettings
    settings=OptimizerSettings(args.drake_minimum_samples,args.drake_major_iterations,
        args.trajopt_collision_mode,args.project_exact_anchors,tuple(args.exact_robot_links),args.drake_refinement_rounds,args.drake_collision_clearance,args.trajopt_segment_length,args.drake_solver,args.decomposition_manifest,args.drake_total_iterations)
    if any(not 0 < value <= 600. for value in args.generation_budgets):raise ValueError('INVALID_BUDGET')
    args.output.mkdir(exist_ok=False)
    cpus=set(map(int,args.cpus.split(',')))
    if not cpus or not cpus<=os.sched_getaffinity(0):raise ValueError('CPU_ALLOCATION_UNAVAILABLE')
    os.sched_setaffinity(0,cpus)
    prefix=Path(get_package_prefix('luggage_planning'))/'lib/luggage_planning'
    worker=prefix/'trajectory_postprocess_worker';validator=prefix/'validate_route_node'
    source=json.loads((args.inputs/'manifest.json').read_text())
    if not source['complete']:raise ValueError('COMPLETE_FROZEN_INPUT_MATRIX_REQUIRED')
    contract=dict(scope='offline_only_no_execution_authority',seeds=[0],
        arms=['original','ompl_totg','drake','trajopt'],expected=7*(1+3*len(args.generation_budgets)),
        optimizer_settings=json.loads(settings.serialize()),contact_manager=args.contact_manager,robot_mesh_policy=args.robot_mesh_policy,derivative_mode=args.derivative_mode,source_sha256=hashlib.sha256((args.inputs/'manifest.json').read_bytes()).hexdigest(),
        tool_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        validator_sha256=hashlib.sha256(validator.read_bytes()).hexdigest(),
        worker_sha256=hashlib.sha256(worker.read_bytes()).hexdigest(),
        domains=list(range(args.domain_base,args.domain_base+7)),cross_request_experience=False,
        cpu_affinity=sorted(os.sched_getaffinity(0)),
        thread_environment={key:os.environ.get(key) for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')},
        generation_budgets_s=args.generation_budgets,certification_reserve_s=30.,views_share_budget=False,
        current_source_scope='immutable_offline_inputs; no live source-read overhead',
        independent_carry_workloads=3,execution_authorized=False,results=[])
    (args.output/'contract.json').write_text(json.dumps(contract,indent=2))
    blobs=args.output/'blobs';blobs.mkdir();stored_bytes=0
    def record(name,data,rows):
        nonlocal stored_bytes
        digest=hashlib.sha256(data).hexdigest();path=blobs/(digest+'.gz')
        if not path.exists():
            compressed=gzip.compress(data,mtime=0)
            if stored_bytes+len(compressed)>2*1024**3 or shutil.disk_usage(args.output).free<50*1024**3:
                raise RuntimeError("EVIDENCE_RESOURCE_LIMIT")
            path.write_bytes(compressed);stored_bytes+=len(compressed)
        rows.append(dict(name=name,sha256=digest,file=str(path.relative_to(args.output)),bytes=len(data)))
    def flush():
        (args.output/'results.json').write_text(json.dumps(contract,indent=2))
    for case_index,identity in enumerate(source['cases']):
        case=identity['name'];folder=args.inputs/case;output=args.output/case;output.mkdir()
        is_view=case.startswith('view');process=node=executor=None;context=rclpy.context.Context()
        native_busy=False
        try:
            for name,digest in identity['hashes'].items():
                if hashlib.sha256((folder/name).read_bytes()).hexdigest()!=digest:raise ValueError('INPUT_HASH_CHANGED')
            fields=(folder/'config.txt').read_text().split();count=int(fields[5]);anchors=tuple(map(int,fields[6:6+count]))
            frozen=FrozenPostprocessInput((folder/'model.urdf').read_text(),(folder/'model.srdf').read_text(),
                (folder/'scene.cdr').read_bytes(),tuple((folder/f'span_{i}.cdr').read_bytes() for i in range(count+1)),
                (folder/'seed.cdr').read_bytes(),anchors,float(fields[3]),float(fields[4]))
            original=decode(frozen.seed_cdr,JointTrajectory)
            end=original.points[-1].time_from_start;original_duration=end.sec+end.nanosec/1e9
            original_request=(folder/'original_request.cdr').read_bytes()
            parameters={'validate_route_v2':{'ros__parameters':dict(robot_description=frozen.robot_description,
                robot_description_semantic=frozen.robot_description_semantic)}}
            params=output/'parameters.yaml';params.write_text(yaml.safe_dump(parameters))
            domain=args.domain_base+case_index;os.environ['ROS_LOCALHOST_ONLY']='1'
            rclpy.init(context=context,domain_id=domain)
            node=rclpy.create_node('postprocess_matrix',context=context)
            executor=rclpy.executors.SingleThreadedExecutor(context=context);executor.add_node(node)
            client=node.create_client(ValidateRouteV2,'/validate_route_v2')
            if client.wait_for_service(timeout_sec=.5):raise RuntimeError('DOMAIN_ALREADY_OCCUPIED')
            log=(output/'validator.log').open('wb')
            process=subprocess.Popen([str(validator),'--ros-args','--params-file',str(params.resolve())],
                env=dict(os.environ,ROS_DOMAIN_ID=str(domain)),stdout=log,stderr=subprocess.STDOUT)
            if not client.wait_for_service(timeout_sec=15.):raise RuntimeError('VALIDATOR_UNAVAILABLE')
            def certify(data,limit,records,label):
                nonlocal native_busy
                began=time.monotonic();request=decode(original_request,ValidateRouteV2.Request)
                if data is not None:
                    trajectory=decode(data,JointTrajectory)
                    if trajectory.joint_names!=original.joint_names:raise ValueError('JOINT_ORDER_CHANGED')
                    required=[original.points[i].positions for i in [0,*anchors,len(original.points)-1]]
                    cursor=0
                    for q in required:
                        while cursor<len(trajectory.points) and trajectory.points[cursor].positions!=q:cursor+=1
                        if cursor==len(trajectory.points):raise ValueError('REQUIRED_ANCHOR_CHANGED')
                        cursor+=1
                    target=request.legs[identity['leg_index']]
                    leg=OperationLeg(target.edge_id,'retreat' if is_view else 'carry','offline','frozen',1,
                        tuple(trajectory.joint_names),tuple(JointKnot(tuple(p.positions),tuple(p.velocities),
                        tuple(p.accelerations),(),p.time_from_start.sec*10**9+p.time_from_start.nanosec) for p in trajectory.points))
                    wire=_wire_leg(leg)
                    target.knots=wire.knots;target.n_samples=wire.n_samples
                    target.sample_times_ns=wire.sample_times_ns;target.sample_positions_flat=wire.sample_positions_flat
                    request.route_digest=hashlib.sha256(b''.join(encode(x) for x in request.legs)).hexdigest()
                request.request_id='postprocess_matrix_'+case+'_'+label
                remaining=limit-time.monotonic()
                if remaining<=0:return None
                request.budget_s=remaining;record(label+'_request',encode(request),records)
                future=client.call_async(request);native_busy=True
                executor.spin_until_future_complete(future,timeout_sec=max(0.,limit-time.monotonic()))
                if not future.done():
                    client.remove_pending_request(future)
                    raise TimeoutError('NATIVE_RPC_DEADLINE_NO_OVERLAPPING_DISPATCH')
                native_busy=False;response=future.result();record(label+'_response',encode(response),records)
                reason=_valid_response(response,request,identity['model_sha256'])
                records.append(dict(name=label+'_certification',elapsed_s=time.monotonic()-began,
                    reason=reason or 'NATIVE_VALID',native_detail=response.detail))
                return None if reason or time.monotonic()>=limit else hashlib.sha256(encode(response)).hexdigest()
            for seed in (0,):
                records=[];began=time.monotonic()
                certificate=certify(None,began+30.,records,f'original_{seed}')
                baseline=dict(case=case,seed=seed,arm='original',certified=certificate is not None,
                    duration_s=original_duration,wall_s=time.monotonic()-began,evidence=records,
                    status='certified' if certificate else 'rejected')
                contract['results'].append(baseline);flush()
                if certificate is None:raise RuntimeError('ORIGINAL_CERTIFICATION_FAILED')
                for arm, generation_budget in ((arm,budget) for budget in args.generation_budgets
                                              for arm in ('ompl_totg','drake','trajopt')):
                    records=[];generation=[0.];certification=[0.];proposed=[None];began=time.monotonic()
                    def generate(limit):
                        start=time.monotonic()
                        try:
                            data=NativePostprocessWorker(worker,scratch_directory=output,backend=arm,generation_cap_s=generation_budget,optimizer_settings=settings,contact_manager=args.contact_manager,robot_mesh_policy=args.robot_mesh_policy,derivative_mode=args.derivative_mode,
                                recorder=lambda name,data:record(name,data,records)).generate(
                                replace(frozen,random_seed=seed),deadline=limit,cancelled=lambda:False)
                            if data:proposed[0]=duration(data)
                            return data
                        finally:generation[0]=time.monotonic()-start
                    def duration(data):
                        value=decode(data,JointTrajectory).points[-1].time_from_start
                        return value.sec+value.nanosec/1e9
                    def verify(data,limit):
                        start=time.monotonic()
                        try:return certify(data,limit,records,f'{arm}_{seed}_{generation_budget:g}')
                        finally:certification[0]=time.monotonic()-start
                    # Research measures feasibility even when optimization costs more
                    # than the saved motion. Runtime adoption policy remains unchanged.
                    candidate=None; candidate_certificate=None; reason='NO_CANDIDATE'
                    try:
                        candidate=generate(began+generation_budget)
                        if candidate is not None:
                            candidate_certificate=verify(candidate,time.monotonic()+30.)
                            reason='NATIVE_VALID' if candidate_certificate else 'CERTIFICATION_REJECTED'
                    except Exception as error:
                        reason=type(error).__name__+':'+str(error)
                    wall=time.monotonic()-began
                    adopted=bool(candidate_certificate and proposed[0]+wall<original_duration)
                    if candidate_certificate and not adopted:reason='CERTIFIED_BUT_NO_NET_GAIN'
                    row=dict(case=case,seed=seed,arm=arm,generation_budget_s=generation_budget,
                        status='adopted' if adopted else 'retained',certified=certificate is not None,
                        candidate_certified=candidate_certificate is not None,adopted=adopted,reason=reason,
                        original_duration_s=original_duration,proposed_duration_s=proposed[0],
                        duration_s=proposed[0] if adopted else original_duration,
                        wall_s=wall,generation_s=generation[0],certification_s=certification[0],
                        evidence=records)
                    row['net_cost_s']=row['duration_s']+wall
                    contract['results'].append(row);flush()
                    print(json.dumps({k:v for k,v in row.items() if k!='evidence'}),flush=True)
                    if native_busy:raise RuntimeError('UNCERTAIN_NATIVE_COMPLETION_STOP_CASE')
        except Exception as error:
            contract.setdefault('errors',[]).append(dict(case=case,reason=type(error).__name__+':'+str(error)));flush()
        finally:
            if process is not None and process.poll() is None:
                process.terminate()
                try:process.wait(timeout=5.)
                except subprocess.TimeoutExpired:process.kill();process.wait()
            if executor is not None:executor.shutdown()
            if node is not None:node.destroy_node()
            if context.ok():context.shutdown()
    contract['observed']=len(contract['results'])
    contract['complete']=contract['observed']==contract['expected'] and not contract.get('errors')
    contract['teardown']='owned_compute_processes_reaped_no_motion_started';flush()
    print(json.dumps(dict(complete=contract['complete'],observed=contract['observed'],errors=contract.get('errors',[]))))
    return 0 if contract['complete'] else 1


if __name__=='__main__':raise SystemExit(main())
