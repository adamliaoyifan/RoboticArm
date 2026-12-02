#!/usr/bin/env python3
"""Finite installed A/B/C native replay of hash-bound historical candidates."""
import argparse
from collections import Counter
from contextlib import contextmanager
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import resource
import shutil
import signal
import subprocess
import threading
import time
from types import SimpleNamespace,MethodType

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix,get_package_share_directory
from rclpy.serialization import serialize_message

from luggage_planning.eval.archived_search_inputs import load_index,candidates_for
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.joint_operation.search_configuration import SearchConfiguration,create_search
from luggage_planning.joint_operation.search_types import SearchContext
from luggage_planning.joint_operation.endpoints import NativeOperationEndpointPort
from luggage_planning.joint_operation.phase_endpoints import NativeOperationPhasePort
from luggage_planning.joint_operation.connection import NativeSnapshotConnectionPort
from luggage_planning.joint_operation.certification import EndpointModel,NativeOperationCertificationPort
from luggage_planning.joint_operation.aperture import ApertureRouter
from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry
from luggage_planning.joint_operation.ik import NativeSnapshotIKPort
from luggage_planning.joint_operation.geometric_check import NativeGeometricPathCheck
from luggage_planning.joint_operation.connection_repair import BoundedConnectionRepair
from luggage_planning.joint_operation.local_branch_search import LocalBranchSearch
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from luggage_description.container_geometry import descriptor_from_scene_config


@contextmanager
def native_backend(run,output,domain):
    xml=(run/'runtime/robot.urdf').read_text();srdf=(run/'runtime/robot.srdf').read_text()
    launch=json.loads((run/'runtime/launch.json').read_bytes())
    if hashlib.sha256((xml+srdf).encode()).hexdigest()!=launch['model_sha256']:raise ValueError('MODEL_CHANGED')
    model_parameters=dict(robot_description=xml,robot_description_semantic=srdf)
    kinematics={'elfin_arm':dict(kinematics_solver='kdl_kinematics_plugin/KDLKinematicsPlugin',
        kinematics_solver_search_resolution=.005,kinematics_solver_timeout=.05)}
    config={'grasp_local_check':{'ros__parameters':dict(model_parameters,robot_description_kinematics=kinematics)},
        'snapshot_joint_path':{'ros__parameters':dict(model_parameters,**{
            'ompl.planner_configs.RRTConnectkConfigDefault.type':'geometric::RRTConnect',
            'ompl.elfin_arm.planner_configs':['RRTConnectkConfigDefault']})},
        'validate_route_v2':{'ros__parameters':model_parameters}}
    output.mkdir();parameters=output/'parameters.yaml';parameters.write_text(yaml.safe_dump(config))
    binaries=Path(get_package_prefix('luggage_planning'))/'lib/luggage_planning'
    processes=[];logs=[];hashes={}
    executor=node=context=worker=None
    try:
        for name in ('grasp_local_check_node','snapshot_joint_path_node','validate_route_node'):
            path=binaries/name;frozen=output/name;shutil.copy2(path,frozen)
            hashes[name]=hashlib.sha256(frozen.read_bytes()).hexdigest()
            log=(output/(name+'.log')).open('wb');logs.append(log)
            processes.append(subprocess.Popen([str(frozen),'--ros-args','--params-file',str(parameters)],
                env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1'),
                stdout=log,stderr=subprocess.STDOUT))
        context=rclpy.context.Context();rclpy.init(context=context,domain_id=domain)
        node=rclpy.create_node('joint_search_archived_replay',context=context)
        executor=rclpy.executors.MultiThreadedExecutor(num_threads=2,context=context);executor.add_node(node)
        worker=threading.Thread(target=executor.spin,daemon=True);worker.start()
        model=EndpointModel(xml,srdf,position_tolerance_m=.002,orientation_tolerance_rad=.02)
        yield node,model,xml,srdf,launch
    finally:
        if executor:executor.shutdown(timeout_sec=3.)
        if worker:worker.join(timeout=3.)
        if node:node.destroy_node()
        if context:context.shutdown()
        for child in processes:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:child.wait(timeout=10.)
                except subprocess.TimeoutExpired:
                    child.terminate()
                    try:child.wait(timeout=5.)
                    except subprocess.TimeoutExpired:child.kill();child.wait(timeout=5.)
        for log in logs:log.close()
        (output/'manifest.json').write_text(json.dumps(dict(
            executable_sha256=hashes,exit_codes=[p.returncode for p in processes],
            worker_joined=worker is None or not worker.is_alive(),model_sha256=launch['model_sha256']),indent=2))


def trial(node,model,launch,inputs,mode,folder,budget,scene,xml,srdf):
    identity,start,candidates,snapshot,input_reports=inputs
    folder.mkdir()
    # Reuse the production boundary collector and its actual stored-byte limit.
    owner=SimpleNamespace(_evidence=str(folder),_evidence_seq=0,_evidence_bytes=0,
        _request_evidence_bytes=0,budget=SimpleNamespace(evidence_byte_limit=1024**3))
    stats=Counter();calls=Counter();certificates=[];began=time.monotonic()
    capture_lock=threading.Lock()
    def record(port,kind,value):
        with capture_lock:JointOperationPrepareNode._record_owned(owner,port+'_'+kind,value)
    def measured(port,name,stage):
        original=getattr(port,name)
        def call(self,*args,**kwargs):
            entered=time.monotonic()
            try:
                value=original(*args,**kwargs)
                if stage=='certification' and value.passed:certificates.append(time.monotonic()-began)
                return value
            finally:
                stats[stage]+=time.monotonic()-entered;calls[stage]+=1
        setattr(port,name,MethodType(call,port))
        return port
    endpoints=measured(NativeOperationEndpointPort(node,max_query_s=2.,
        recorder=lambda kind,raw:record('local',kind,raw)),'solve','local_combined')
    phases=measured(NativeOperationPhasePort(node,max_query_s=2.,
        recorder=lambda kind,raw:record('local_phase',kind,raw)),'solve_phase','local_phase')
    connections=measured(NativeSnapshotConnectionPort(node,max_edge_s=5.,
        recorder=lambda kind,value:record('connection',kind,value)),'connect','connection')
    ik=measured(NativeSnapshotIKPort(node,model,recorder=lambda kind,raw:record('aperture_ik',kind,raw)),
        'refine','ik')
    check=measured(NativeGeometricPathCheck(node,max_query_s=5.,
        recorder=lambda kind,value:record('connection_check',kind,value)),'check','geometric_check')
    repair=BoundedConnectionRepair(connections,check,max_repairs=2)
    router=ApertureRouter(ApertureGeometry.from_scene(scene),model,ik,connections,
        max_points=6,max_seeds=3,hull=descriptor_from_scene_config(scene),connection_repair=repair)
    # Archived native candidates already contain their original Atlas entry seeds.
    # The aperture proposal atlas is explicitly identical across A/B/C.
    from luggage_planning.joint_operation.atlas import load_operation_atlas
    share=Path(get_package_share_directory('luggage_planning'))
    source=launch['operation_atlas']['parameters']
    paths=[]
    for key in ('atlas_npz','atlas_yaml','atlas_qualification_file'):
        original=Path(source[key]);parts=original.parts
        relative=Path(*parts[parts.index('luggage_planning',parts.index('share'))+1:])
        paths.append(share/relative)
    scene_path=Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    router.atlas=load_operation_atlas(*paths,scene_path,robot_description=xml,robot_description_semantic=srdf,
        model_sha256=model.model_sha256,scene_revision=identity.scene_revision,world_from_container=snapshot.world_from_container)
    if router.atlas.source.artifact_sha256!=launch['operation_atlas']['artifact_sha256']:
        raise ValueError('ARCHIVED_ATLAS_BYTES_CHANGED')
    vmax,amax=cartesian_joint_limits(.2,.1)
    cert=measured(NativeOperationCertificationPort(node,model,velocity_limits=(vmax,)*6,
        acceleration_limits=(amax,)*6,release_drop_m=.05,aperture_router=router,
        recorder=lambda kind,raw:record('certification',kind,raw)),'certify','certification')
    for port in (endpoints,phases,connections,cert,ik,check):
        if not port.client.wait_for_service(timeout_sec=10.):raise ValueError('NATIVE_REPLAY_BACKEND_UNAVAILABLE')
    planner,_=create_search(SearchConfiguration(mode),endpoints,connections,cert,
        phase_factory=lambda:phases,velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=5.,
        max_candidates=64,max_branch_attempts=32,max_branch_attempts_per_candidate=2,
        aperture_router=router,path_cache=None,branch_search=LocalBranchSearch(model))
    (folder/'inputs.json').write_text(json.dumps(input_reports,indent=2))
    began=time.monotonic();deadline=began+budget
    options=dict(budget_s=budget,absolute_deadline=deadline,solution_score=lambda plan:(0,))
    if mode!='legacy':
        options['search_context']=SearchContext(identity,snapshot,start,'archived-exact-tool',
            ('wdh','dwh'),'archived-fixed-candidate-pool',deadline)
    if mode=='joint':
        options['group_for']=lambda c:(False,c.world_from_settled_box.translation[1],0,'wdh')
    try:
        result=planner.prepare(identity,start,candidates,**options)
        total=time.monotonic()-began
        session=next((row[1] for row in result.trace if row[0]=='search_session'),None)
        report=dict(mode=mode,status=result.status,total_wall_s=total,
            first_complete_plan_s=certificates[0] if certificates else None,
            certified_plans=len(certificates),improvement_s=None if not certificates else total-certificates[0],
            port_wall_s=dict(stats),port_invocations=dict(calls),session=session,
            overhead_including_cache_and_scheduling_s=max(0.,total-sum(stats.values())),
            cache_only_wall_s='not_evaluated',scene_construction_scope='measured separately before each case',
            process_peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
            plan_digest=result.plan.plan_digest if result.plan else None,trace=result.trace,
            evidence_stored_bytes=owner._evidence_bytes,budget_s=budget)
        if result.plan:(folder/'plan.json').write_text(json.dumps(asdict(result.plan),indent=2))
    except Exception as error:
        report=dict(mode=mode,status='ERROR',reason=type(error).__name__+':'+str(error),
                    total_wall_s=time.monotonic()-began,budget_s=budget)
        raise
    finally:
        if 'report' in locals():(folder/'result.json').write_text(json.dumps(report,indent=2))
        # Destroy clients only after synchronous calls returned; late responses
        # remain bound to the same trial recorder until the backend teardown.
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--index',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--cases',nargs='+',required=True)
    parser.add_argument('--candidate-limit',type=int,default=2)
    parser.add_argument('--rounds',type=int,default=5)
    parser.add_argument('--wall-time-s',type=float,required=True)
    parser.add_argument('--domain',type=int,default=176)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    index=load_index(args.index);by_id={row['case_id']:row for row in index['cases']}
    selected=[by_id[name] for name in args.cases]
    if args.rounds!=5:raise ValueError('FIVE_DECLARED_ROUNDS_REQUIRED')
    result=dict(scope=index['scope'],rounds=5,candidate_limit=args.candidate_limit,trials=[],
        full_prepare_pipeline='not_evaluated',performance='not_evaluated',capacity='not_evaluated',
        index_sha256=hashlib.sha256((args.index/'manifest.json').read_bytes()).hexdigest(),
        selected_cases=args.cases,unselected_cases=sorted(set(by_id)-set(args.cases)))
    deadline=time.monotonic()+args.wall_time_s
    def save():(args.output/'summary.json').write_text(json.dumps(result,indent=2))
    save()
    run=Path(selected[0]['run'])
    scene_path=Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    scene=yaml.safe_load(scene_path.read_bytes())
    with native_backend(run,args.output/'native',args.domain) as (node,model,xml,srdf,launch):
        for repeat in range(5):
            for case in selected:
                modes=('legacy','shared','joint') if repeat%2==0 else ('joint','shared','legacy')
                for mode in modes:
                    if (time.monotonic()+case['budget_s']>deadline or (args.output/'stop_after_trial').exists()
                            or shutil.disk_usage(args.output).free<148*1024**3):
                        result['stop_reason']='OWNER_TIME_OR_RESOURCE_LIMIT';save();return
                    started=time.monotonic()
                    inputs=candidates_for(case,limit=args.candidate_limit)
                    input_wall=time.monotonic()-started
                    if inputs[0].model_sha256!=model.model_sha256:raise ValueError('MULTIPLE_ARCHIVED_MODELS')
                    name=str(repeat)+'_'+case['case_id'].replace(':','_')+'_'+mode
                    print('BEGIN',name,flush=True)
                    row=trial(node,model,launch,inputs,mode,args.output/name,case['budget_s'],scene,xml,srdf)
                    row.update(case=case['case_id'],repeat=repeat,input_reconstruction_wall_s=input_wall)
                    result['trials'].append(row);save()
                    print('END',name,row['status'],round(row['total_wall_s'],3),flush=True)
        result['stop_reason']='DECLARED_MATRIX_COMPLETE';save()


if __name__=='__main__':main()
