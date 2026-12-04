"""Fixed offline postprocessing comparison. No execution clients or motion."""
import argparse,gzip,hashlib,json,os,subprocess,time
from dataclasses import replace
from pathlib import Path


def main():
    import yaml,rclpy,rclpy.executors
    from rclpy.serialization import deserialize_message as decode,serialize_message as encode
    from trajectory_msgs.msg import JointTrajectory
    from luggage_msgs.srv import ValidateRouteV2
    from ament_index_python.packages import get_package_prefix
    from luggage_planning.trajectory_postprocess.native_worker import FrozenPostprocessInput,NativePostprocessWorker
    from luggage_planning.trajectory_postprocess.bounded import PostprocessBudget
    from luggage_planning.joint_operation.certification import _wire_leg,_valid_response
    from luggage_planning.joint_operation.contracts import OperationLeg,JointKnot
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--cpus',required=True,help='Frozen logical CPUs, include both siblings of each physical core')
    args=parser.parse_args();args.output.mkdir(exist_ok=False)
    cpus=set(map(int,args.cpus.split(',')))
    if not cpus or not cpus<=os.sched_getaffinity(0):raise ValueError('CPU_ALLOCATION_UNAVAILABLE')
    os.sched_setaffinity(0,cpus)
    prefix=Path(get_package_prefix('luggage_planning'))/'lib/luggage_planning'
    worker=prefix/'trajectory_postprocess_worker';validator=prefix/'validate_route_node'
    source=json.loads((args.inputs/'manifest.json').read_text())
    if not source['complete']:raise ValueError('COMPLETE_FROZEN_INPUT_MATRIX_REQUIRED')
    contract=dict(scope='offline_only_no_execution_authority',seeds=[0,1,2],
        arms=['original','ompl_totg','drake','trajopt'],expected=84,
        source_sha256=hashlib.sha256((args.inputs/'manifest.json').read_bytes()).hexdigest(),
        tool_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        validator_sha256=hashlib.sha256(validator.read_bytes()).hexdigest(),
        worker_sha256=hashlib.sha256(worker.read_bytes()).hexdigest(),
        domains=list(range(37,44)),cross_request_experience=False,
        cpu_affinity=sorted(os.sched_getaffinity(0)),
        thread_environment={key:os.environ.get(key) for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')},
        carry_generation_s=10.,carry_total_s=15.,view_generation_s=1.,view_total_s=2.,views_per_box_s=5.,
        current_source_scope='immutable_offline_inputs; no live source-read overhead',
        independent_carry_workloads=3,execution_authorized=False,results=[])
    (args.output/'contract.json').write_text(json.dumps(contract,indent=2))
    blobs=args.output/'blobs';blobs.mkdir();view_budgets={}
    def record(name,data,rows):
        digest=hashlib.sha256(data).hexdigest();path=blobs/(digest+'.gz')
        if not path.exists():path.write_bytes(gzip.compress(data,mtime=0))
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
            domain=37+case_index;os.environ['ROS_LOCALHOST_ONLY']='1'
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
            for seed in (0,1,2):
                records=[];began=time.monotonic()
                certificate=certify(None,began+5.,records,f'original_{seed}')
                baseline=dict(case=case,seed=seed,arm='original',certified=certificate is not None,
                    duration_s=original_duration,wall_s=time.monotonic()-began,evidence=records,
                    status='certified' if certificate else 'rejected')
                contract['results'].append(baseline);flush()
                if certificate is None:raise RuntimeError('ORIGINAL_CERTIFICATION_FAILED')
                for arm in ('ompl_totg','drake','trajopt'):
                    records=[];generation=[0.];certification=[0.];proposed=[None];began=time.monotonic()
                    def generate(limit):
                        start=time.monotonic()
                        try:
                            data=NativePostprocessWorker(worker,scratch_directory=output,backend=arm,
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
                        try:return certify(data,limit,records,f'{arm}_{seed}')
                        finally:certification[0]=time.monotonic()-start
                    budget=(view_budgets.setdefault((arm,seed),PostprocessBudget(5.))
                            if is_view else PostprocessBudget(15.))
                    allowance_before=budget.remaining_s
                    result=budget.improve(frozen.seed_cdr,certificate,original_duration_s=original_duration,
                        per_call_s=2. if is_view else 15.,generation_s=1. if is_view else 10.,
                        deadline=began+30.,cancelled=lambda:False,current=lambda:True,
                        generate=generate,certify=verify,duration=duration)
                    row=dict(case=case,seed=seed,arm=arm,status='adopted' if result.adopted else 'retained',
                        certified=result.certificate is not None,adopted=result.adopted,reason=result.reason,
                        original_duration_s=original_duration,proposed_duration_s=proposed[0],
                        duration_s=duration(result.trajectory) if result.trajectory else None,
                        wall_s=allowance_before-budget.remaining_s,reported_elapsed_s=result.elapsed_s,generation_s=generation[0],certification_s=certification[0],
                        budget_remaining_s=budget.remaining_s,evidence=records)
                    if row['duration_s'] is not None:row['net_cost_s']=row['duration_s']+row['wall_s']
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
