"""Isolated native P3 diagnostic launcher; original model, no simulator."""
import hashlib,json,os,subprocess,signal,time
from pathlib import Path
import yaml
import continuous_ik_probe as probe
ROOT=probe.ROOT
HERE=Path(__file__).resolve().parent
runtime=ROOT/'docs/status/evidence/five_box_mixed_closed_loop/20261208/three_box_lidar_cpp_03/runtime'
xml=(runtime/'robot.urdf').read_text();srdf=(runtime/'robot.srdf').read_text()
assert hashlib.sha256((xml+srdf).encode()).hexdigest()=='00d42e724f39bdf6676170cdc240c63783327fb3a783346bd9ffc186262d582a'
common=dict(robot_description=xml,robot_description_semantic=srdf)
config={'grasp_local_check':{'ros__parameters':dict(common,robot_description_kinematics={'elfin_arm':{
    'kinematics_solver':'kdl_kinematics_plugin/KDLKinematicsPlugin','kinematics_solver_search_resolution':.005,'kinematics_solver_timeout':.05}})},
    'snapshot_joint_path':{'ros__parameters':dict(common,connection_backend='eit_star',connection_direct_check=True,
        connection_random_seed=1,joint_check_step_rad=.01,max_checked_states=50000,
        **{'ompl.planner_configs.RRTConnectkConfigDefault.type':'geometric::RRTConnect','ompl.elfin_arm.planner_configs':['RRTConnectkConfigDefault']})}}
params=HERE/'native_parameters.yaml';params.write_text(yaml.safe_dump(config))
env=dict(os.environ,ROS_DOMAIN_ID='189',ROS_LOCALHOST_ONLY='1')
processes=[];logs=[]
manifest=dict(binaries={},parameters_sha256=probe.sha(params.read_bytes()),domain=189,teardown=False)
try:
    for name in ('grasp_local_check_node','snapshot_joint_path_node'):
        binary=ROOT/'install-g0/luggage_planning/lib/luggage_planning'/name
        manifest['binaries'][str(binary)]=probe.sha(binary.read_bytes())
        log=open(HERE/(name+'.run2.log'),'x');logs.append(log)
        processes.append(subprocess.Popen([str(binary),'--ros-args','--params-file',str(params)],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    (HERE/'native_manifest_run2.json').write_text(json.dumps(manifest,indent=2)+'\n')
    subprocess.run(['/usr/bin/python3',str(HERE/'continuous_ik_probe.py'),'--max-steps','320','--output',str(HERE/'matrix320_run2')],env=env,check=True)
finally:
    for p in processes:
        if p.poll() is None:os.killpg(p.pid,signal.SIGTERM)
    for p in processes:
        try:p.wait(timeout=10)
        except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
    for log in logs:log.close()
    manifest['teardown']=True
    (HERE/'native_manifest_run2.json').write_text(json.dumps(manifest,indent=2)+'\n')
