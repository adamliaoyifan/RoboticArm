"""One bounded two-arm native carry comparison; no execution or Gazebo."""
import copy,gzip,hashlib,json,os,signal,subprocess,threading,time
from pathlib import Path
from types import SimpleNamespace as NS
from collections import Counter
import yaml,numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.serialization import serialize_message,deserialize_message
from rclpy.executors import SingleThreadedExecutor
from moveit_msgs.msg import PlanningScene,CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
from luggage_msgs.srv import RefineSnapshotToolTargetV2
from luggage_planning.joint_operation.aperture import ApertureRouter
from luggage_planning.joint_operation.connection import NativeSnapshotConnectionPort
from luggage_planning.joint_operation.ik import ik_evidence
from luggage_planning.joint_operation.scenes import _pose
from luggage_planning.placement_prior.contracts import Transform
import sys
sys.path.insert(0,'/home/adamliao/work/elfin_humble_ws/docs/status/evidence/g12_atlas_binding_repair/20261124')
from carry_replay_inputs import BASE,NEW,PREFIX,load_inputs,qualify,pose,sha
GEN1=BASE
BASE=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/g12_atlas_native_timing/20261124')

class StopBudget(Exception):pass

def main():
    folder=BASE/'carry_native01';folder.mkdir(exist_ok=False)
    started=time.monotonic();deadline=started+266.;counts=Counter(ik=1);records=[];units=[];controls=[]
    # Charge previous generation and reserve metadata/log space before sending.
    prior_paths=[p for p in (GEN1/'carry_native01').rglob('*') if p.is_file()]
    counts['prior_artifact_bytes']=sum(p.stat().st_size for p in prior_paths)
    counts['stored_bytes']=counts['prior_artifact_bytes']+16*1024*1024
    summary=dict(schema='g12-carry-comparison-v2',plan_revision='af5823539de1466fa85a9d9e863e339c948a4ab8',prior_ik_calls=1,prior_wall_s=3.656723476,active_search_wall_cap_s=266,teardown_reserve_s=30,metadata_reserve_bytes=16*1024*1024,scope='Eight archived carry branches, same full scene/model/budgets. No physical execution, no whole-plan claim.',units=units,controls=controls)
    processes=[];logs=[];node=None;context=None;executor=None;worker=None
    def check(kind=None,size=0):
        if time.monotonic()>=deadline:raise StopBudget('WALL_CAP')
        if kind=='ik' and counts['ik']>=1024:raise StopBudget('IK_CAP')
        if kind=='connection' and counts['connection']>=32:raise StopBudget('CONNECTION_CAP')
        if counts['stored_bytes']+size>256*1024*1024:raise StopBudget('ARTIFACT_CAP')
    def record(port,kind,message):
        raw=serialize_message(message);stored=gzip.compress(raw,compresslevel=1)
        check(size=len(stored));name=f'{len(records):04d}_{port}_{kind}.cdr.gz';(folder/name).write_bytes(stored)
        counts['stored_bytes']+=len(stored)
        records.append(dict(port=port,kind=kind,file=name,bytes=len(raw),stored_bytes=len(stored),sha256=sha(raw),stored_sha256=sha(stored),request_id=message.request_id))
    try:
        data=load_inputs();summary['parity']=qualify(data)
        # Bind the exact installed kinematics bytes to the old frozen build.
        kp=PREFIX/'elfin_moveit_config/share/elfin_moveit_config/config/kinematics.yaml'
        oldbuild=BASE.parents[1]/'g12_static_sync_repair/20261124/build01/manifest.json'
        expected=json.loads(oldbuild.read_text())['source_before']['src/elfin_moveit_config/config/kinematics.yaml']
        assert sha(kp.read_bytes())==expected
        kinematics={'robot_description_kinematics':yaml.safe_load(kp.read_text())}
        params=dict(robot_description=data.xml,robot_description_semantic=data.srdf)
        config={'grasp_local_check':{'ros__parameters':dict(params,**kinematics)},'snapshot_joint_path':{'ros__parameters':dict(params,**{
            'ompl.planner_configs.RRTConnectkConfigDefault.type':'geometric::RRTConnect','ompl.elfin_arm.planner_configs':['RRTConnectkConfigDefault']})}}
        pp=folder/'parameters.yaml';pp.write_text(yaml.safe_dump(config))
        summary['parameters_sha256']=sha(pp.read_bytes());summary['kinematics_sha256']=expected
        counts['stored_bytes']+=pp.stat().st_size
        for name,exe in [('local','grasp_local_check_node'),('connection','snapshot_joint_path_node')]:
            executable=NEW/'luggage_planning/lib/luggage_planning'/exe
            log=(folder/(name+'.log')).open('wb');logs.append(log)
            process=subprocess.Popen([str(executable),'--ros-args','--params-file',str(pp)],stdout=log,stderr=subprocess.STDOUT,
                env=dict(os.environ,ROS_DOMAIN_ID='176',ROS_LOCALHOST_ONLY='1'))
            processes.append(process);summary.setdefault('executables',[]).append(dict(path=str(executable),sha256=sha(executable.read_bytes()),pid=process.pid))
        os.environ['ROS_LOCALHOST_ONLY']='1';context=rclpy.context.Context();rclpy.init(context=context,domain_id=176)
        node=rclpy.create_node('bounded_g12_carry_replay',context=context)
        executor=SingleThreadedExecutor(context=context);executor.add_node(node)
        worker=threading.Thread(target=executor.spin,daemon=True);worker.start()
        client=node.create_client(RefineSnapshotToolTargetV2,'/joint_operation/refine_snapshot_tool_target')
        connections=NativeSnapshotConnectionPort(node,max_edge_s=5.,recorder=lambda kind,msg:record('connection',kind,msg))
        assert client.wait_for_service(timeout_sec=10.) and connections.client.wait_for_service(timeout_sec=10.)
        def call(req):
            check('ik');counts['ik']+=1;record('ik','request',req)
            began=time.monotonic();future=client.call_async(req);event=threading.Event();future.add_done_callback(lambda _:event.set())
            if not event.wait(min(10.,max(0.,deadline-time.monotonic()))):raise StopBudget('RPC_NO_REPLY')
            response=future.result();record('ik','response',response)
            assert all(getattr(req,k)==getattr(response,k) for k in ('request_id','snapshot_id','model_sha256','scene_sha256'))
            return response,time.monotonic()-began
        def control(name,req,expect):
            response,elapsed=call(req);passed=expect(response)
            controls.append(dict(name=name,passed=bool(passed),complete=response.complete,success=response.success,reason=response.reason,
                diagnostics=json.loads(response.diagnostics_json),elapsed_wall_s=elapsed,elapsed_native_s=response.elapsed_s))
            assert passed,'CONTROL_FAILED:'+name
        template=copy.deepcopy(data.units[0].requests[0]);goal=data.units[0].goal
        matrix=data.model.urdf.tcp(goal,data.model.path)
        template.request_id='g12-control-known-local-place-entry';template.seed_joints=list(goal)
        template.world_from_tool=_pose(Transform.from_matrix(matrix))
        cold,wall=call(template)
        controls.append(dict(name='cold_first_request_measurement',measurement_only=True,complete=cold.complete,success=cold.success,
            reason=cold.reason,elapsed_wall_s=wall,elapsed_native_s=cold.elapsed_s,diagnostics=json.loads(cold.diagnostics_json)))
        assert all(getattr(template,k)==getattr(cold,k) for k in ('request_id','snapshot_id','model_sha256','scene_sha256'))
        assert 'timings_s' in controls[-1]['diagnostics']
        template.request_id='g12-control-warm-known-local-place-entry'
        control('warm_same_scene_fk_seed_positive',template,lambda r:r.complete and r.success and r.reason=='EXACT_TARGET_CHECKED')
        limited=copy.deepcopy(template);limited.request_id='g12-control-limit';limited.seed_joints=[100.]*6
        control('limit_negative',limited,lambda r:not r.success and r.reason=='INVALID_QUERY: seed outside joint bounds')
        collision=copy.deepcopy(template);collision.request_id='g12-control-collision'
        scene=deserialize_message(bytes(collision.scene_cdr),PlanningScene)
        obj=CollisionObject();obj.id='g12-control-solid-obstacle';obj.header.frame_id='world';obj.operation=CollisionObject.ADD
        obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.5,.5,.5])]
        at=copy.deepcopy(template.world_from_tool);at.orientation.x=at.orientation.y=at.orientation.z=0.;at.orientation.w=1.
        obj.primitive_poses=[at];scene.world.collision_objects.append(obj)
        collision.scene_cdr=list(serialize_message(scene));collision.scene_sha256=sha(bytes(collision.scene_cdr))
        control('collision_negative',collision,lambda r:not r.success and r.complete and r.reason=='NO_VALID_IK' and 'g12-control-solid-obstacle' in r.diagnostics_json)
        class CheckedConnections:
            def connect(self,*args,**kwargs):
                check('connection');counts['connection']+=1;return connections.connect(*args,**kwargs)
        class ReplayIK:
            def __init__(self,unit,result):self.unit,self.result=unit,result
            def refine(self,snapshot,target,seed,*,request_id,**kwargs):
                # Plane inputs are cloned from the archive, preserving their
                # exact target/model/scene/budget. Only an atlas seed varies.
                branch,suffix=request_id.split(':aperture:',1)
                prefix=branch+':aperture:'+':'.join(suffix.split(':')[:2])
                if request_id.endswith(':plane'):
                    archived=next(r for r in self.unit.requests if r.request_id.startswith(prefix+':') and r.request_id.endswith(':plane'))
                    req=copy.deepcopy(archived);expected=pose(req.world_from_tool)
                    assert np.linalg.norm(np.asarray(target.translation)-expected.translation)<1e-12
                    assert (Rotation.from_quat(target.quaternion_xyzw).inv()*Rotation.from_quat(expected.quaternion_xyzw)).magnitude()<1e-12
                else:
                    req=copy.deepcopy(self.unit.requests[0]);req.world_from_tool=_pose(target)
                req.request_id=request_id;req.seed_joints=list(seed)
                response,elapsed=call(req);evidence=ik_evidence(response,req,data.model)
                self.result['ik'].append(dict(request_id=request_id,seed=list(seed),target_xyz=list(target.translation),reason=evidence.reason,
                    native_reason=response.reason,complete=evidence.complete,success=evidence.success,checked_states=response.checked_states,
                    native_elapsed_s=response.elapsed_s,wall_elapsed_s=elapsed,diagnostics=json.loads(response.diagnostics_json)))
                return evidence
        # Same unit order and unchanged archived budgets in both arms; once per arm.
        for mode in ('online','atlas'):
            for unit in data.units:
                check();result=dict(mode=mode,branch=unit.branch,ik=[],trace=[]);units.append(result)
                ik=ReplayIK(unit,result);router=ApertureRouter(data.aperture,data.model,ik,CheckedConnections(),
                    max_points=6,max_seeds=3,hull=data.hull,atlas=data.reader if mode=='atlas' else None)
                began=time.monotonic();outcome=router.connect(unit.candidate,unit.start,unit.goal,request_id=unit.branch,
                    deadline=deadline,cancelled=lambda:False,trace=result['trace'])
                result.update(complete=True,success=outcome.success,reason=outcome.reason,elapsed_s=time.monotonic()-began)
        summary['execution']='complete';summary['comparison_complete']=len(units)==16 and all(u.get('complete') for u in units)
    except StopBudget as e:summary.update(execution='bounded_stop',reason=str(e),comparison_complete=False)
    except BaseException as e:
        summary.update(execution='error',reason=type(e).__name__+':'+str(e),comparison_complete=False)
        import traceback;summary['traceback']=traceback.format_exc()
    finally:
        if executor:executor.shutdown(timeout_sec=2.)
        if worker:worker.join(timeout=2.)
        if node:node.destroy_node()
        if context and context.ok():context.shutdown()
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=5.)
                except subprocess.TimeoutExpired:process.kill();process.wait(timeout=5.)
        for log in logs:log.close()
        summary.update(counts=dict(counts),elapsed_s=time.monotonic()-started,teardown_exit_codes=[p.returncode for p in processes],records=records,
            remaining_units_not_evaluated=max(0,16-sum(u.get('complete',False) for u in units)))
        (folder/'summary.json').write_text(json.dumps(summary,indent=2))
        print(json.dumps({k:v for k,v in summary.items() if k not in ('units','records','parity','traceback')}))
    return 0 if summary.get('comparison_complete') else 2
if __name__=='__main__':
    if sys.argv[1:]==['--dry-run']:
        data=load_inputs();qualify(data)
        inventory=json.loads((GEN1/'carry_seed_inventory01.json').read_text())
        for entry in inventory['offered']:
            branch,suffix=entry['request_id'].split(':aperture:',1)
            prefix=branch+':aperture:'+':'.join(suffix.split(':')[:2])
            unit=next(u for u in data.units if u.branch==branch)
            assert any(r.request_id.startswith(prefix+':') and r.request_id.endswith(':plane') for r in unit.requests)
        print(json.dumps(dict(passed=True,branches=8,modes=2,planned_plane_plus_control_calls=964,prior_ik_calls=1,remaining_ik_cap=1023,
            connection_cap=32,wall_s=296,artifact_bytes=256*1024*1024,seed_tags_checked=576,native_calls=0)))
    elif sys.argv[1:]==['--execute-frozen']:
        freeze=json.loads((BASE/'replay_freeze.json').read_text())
        for name,expected in freeze['files'].items():assert sha(Path(name).read_bytes())==expected,name
        assert freeze['plan_revision']=='af5823539de1466fa85a9d9e863e339c948a4ab8'
        raise SystemExit(main())
    else:raise SystemExit('Use --dry-run or the frozen --execute-frozen procedure.')
