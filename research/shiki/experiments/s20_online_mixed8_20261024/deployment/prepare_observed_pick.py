"""Prepare the taught observation/contact/lift/entry chain from real input.

Only existing FK/IK/CAD planning runs here. Attachment after contact is an
observed-geometry hypothesis for loaded planning, never a hardware seal ACK.
No SDK connection, enable, pump output or physical motion is performed.
"""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import sys
import time
from current_profile import load_profile
from nominal_box_model import planning_box

HERE=Path(__file__).resolve().parent
EXPERIMENT=HERE.parent
ROOT=EXPERIMENT.parents[1]
sys.path[:0]=[str(EXPERIMENT),str(EXPERIMENT/'perception'),str(ROOT/'experiments/s20_greedy_async_20261023')]


def main(argv=None, runtime_pool=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation',type=Path,required=True)
    p.add_argument('--grasp',type=Path,required=True)
    p.add_argument('--snapshot',type=Path,required=True)
    p.add_argument('--site-urdf',type=Path,required=True)
    p.add_argument('--waypoints',type=Path,default=HERE/'pick_waypoints.json')
    p.add_argument('--scene-state',type=Path)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args(argv);a.output.mkdir(parents=True,exist_ok=False)
    import numpy as np
    from scipy.spatial.transform import Rotation
    import newton
    from suitcase_capture import make_runtime
    from observed_collision import Collision
    from servoj_reference import prepare_reference
    from prepare_observed_place import serial
    from pick_reference_recorder import PickReferenceRecorder
    began=time.monotonic()
    observation=json.loads(a.observation.read_text());fitted=observation['fitted']
    grasp=json.loads(a.grasp.read_text())['selected'];snapshot=json.loads(a.snapshot.read_text())
    waypoints=json.loads(a.waypoints.read_text())
    profile=load_profile();options=dict(profile['packing']['worker_options'],planner_backend=os.environ.get('S20_PLANNER_BACKEND','custom'))
    policy=options.get('joint_policy')
    scene=json.loads(a.scene_state.read_text()) if a.scene_state else {}
    prefix=scene.get('catalog',[])
    fitted=planning_box(fitted,profile,len(prefix))
    reuse=dict(reused=False,model_builds=1)
    if runtime_pool is None:
        r=make_runtime(a.output/'runtime',prefix+[fitted['dimensions_m']],site_urdf=a.site_urdf,
                       static_boxes=options.get('static_boxes',[]))
        r.collision=Collision(r.w)
    else:
        from planning_runtime import runtime_catalog
        catalog=runtime_catalog(profile,prefix,fitted['dimensions_m'])
        r,reuse=runtime_pool.pick(a.output/'runtime',catalog,a.site_urdf,options,waypoints)
    r.planner_options=dict(options)
    initialization_s=time.monotonic()-began
    box=np.array(fitted['T_world_box']);body=r.boxes[len(prefix)]
    r.fixed={b:np.array([100.,100.,100.,0.,0.,0.,1.]) for b in r.boxes}
    r.fixed[body]=np.r_[box[:3,3],Rotation.from_matrix(box[:3,:3]).as_quat()]
    r.fixed.update({r.boxes[i]:np.array(scene['placed_world_poses'][f'B{i+1}']) for i in range(len(prefix))})
    r.collision.arrived=set(range(len(prefix)+1));r.collision.current_source=len(prefix)
    r.history.clear();r.qs.clear();r.stages.clear();r.simtime.clear();r.t=0.
    r.frame(np.array(snapshot['q_rad']),'MEASURED_START')
    recorder=PickReferenceRecorder(r,a.site_urdf)
    r.execute=recorder.execute
    r.frame=recorder.frame
    from preflight_timing import partition
    stage_timing={}
    @contextmanager
    def stage_clock(stage):
        tick=time.monotonic()
        try:yield
        finally:stage_timing[stage]=stage_timing.get(stage,0.)+time.monotonic()-tick
    use_moveit=options.get('planner_backend')=='moveit'
    if not hasattr(r,'_custom_native_move'):r._custom_native_move=r.move
    r.move=r._custom_native_move
    def bridge():
        from moveit_bridge import MoveItBridge
        if not hasattr(r,'moveit_bridge'):r.moveit_bridge=MoveItBridge(r)
        return r.moveit_bridge
    def moveit_reference(rows,result,stage,duration):
        from straight_place.joint_quality import retime as legacy_retime,check_margin
        from straight_place.moveit_timing import bounded_timed_reference,effective_pick_policy
        from servoj_reference import load_profile as speed_profile
        phase_policy=effective_pick_policy(policy,speed_profile(),'approach' if stage=='CONTACT' else 'normal')
        timed=result.get('duration_s',0.)>0
        duration=max(duration,result.get('duration_s',0.))
        grid=(bounded_timed_reference(rows,duration,phase_policy) if timed else legacy_retime(rows,duration,phase_policy))
        check_margin(grid,r.ik.model,policy)
        # Timed Pilz samples are clock samples, not additional geometric knots.
        # Keep the existing 3 cm body-travel bound and joint reversals in Recorder.
        recorder.anchor_knots=np.asarray([rows[0],rows[-1]]) if timed else np.asarray(rows)
        reference=dict(velocities_deg_s=np.degrees(np.vstack([np.zeros((1,6)),np.diff(grid,axis=0)/.02])).tolist())
        retain_velocity(reference)
        report['stages'].append(dict(stage=stage,reference_duration_s=(len(grid)-1)*.02,source_duration_s=duration,phase='approach' if stage=='CONTACT' else 'normal',planner_backend='moveit'))
        return grid,(len(grid)-1)*.02
    if use_moveit:
        def moveit_move(poses,stage,duration,reference_transform=None):
            began_stage=time.monotonic()
            for position,quaternion in poses:
                rows,result=bridge().plan(r.q,position,quaternion,'PICK_'+stage)
                grid,elapsed=moveit_reference(rows,result,stage,duration)
                planning_s=time.monotonic()-began_stage;execution=r.execute(grid,stage)
                r.events.append(dict(stage=stage,planning_s=planning_s,execution_wall_s=execution,reference_s=elapsed,planner_backend='moveit'))
        r.move=moveit_move
    velocity_rows={}
    def constrain(reference):
        if policy:
            from straight_place.joint_quality import retime as bound, check_margin
            q=bound(np.radians(reference['positions_deg']),reference['duration_s'],policy)
            check_margin(q,r.ik.model,policy)
            reference.update(positions_deg=np.degrees(q).tolist(),
                velocities_deg_s=np.degrees(np.vstack([np.zeros((1,6)),np.diff(q,axis=0)/.02])).tolist(),
                duration_s=(len(q)-1)*.02)
        return reference
    def retain_velocity(reference):
        start=len(r.qs)
        velocity_rows.update({start+i:np.radians(v) for i,v in
            enumerate(reference['velocities_deg_s'])})
    report=dict(scope=__doc__,success=False,motion_sent=False,io_written=False,
        planning_box_dimensions_m=fitted['dimensions_m'],
        nominal_planning_model=fitted.get('nominal_planning_model'),
        snapshot=str(a.snapshot),observation=str(a.observation),site_urdf=str(a.site_urdf),
        task_mode=profile['task_mode'],handoff_waypoint=profile['handoff_waypoint'],stages=[],attachment_confirmed=False,observed_ground_used=True,
        ground_plane=fitted['ground_plane'],joint_limits_source='Existing selected live controller limits, unchanged')
    # Replace only the generic pickup ground with the actual observed plane.
    ground=np.array(fitted['ground_plane'],float);ground/=np.linalg.norm(ground[:3])
    normal=ground[:3]
    ground_rotation=Rotation.align_vectors([normal],[[0,0,1]])[0]
    transforms=r.model.shape_transform.numpy()
    index=r.model.shape_label.index('world_ground')
    half_height=r.model.shape_scale.numpy()[index,2]
    transforms[index]=np.r_[-ground[3]*normal-normal*half_height,ground_rotation.as_quat()]
    r.model.shape_transform.assign(transforms);r.collision.local[index]=transforms[index]
    # A tilted top-face OBB can intersect its observed support plane before
    # lift. Permit only that measured initial overlap, never a deeper one.
    half_extent=np.abs(box[:3,:3].T@normal)@(np.array(fitted['dimensions_m'])/2)
    r.collision.source_ground_reference_depth_m=max(0.,float(
        half_extent-normal@box[:3,3]-ground[3]))
    report['initial_source_ground_proxy_overlap_m']=r.collision.source_ground_reference_depth_m
    def retime(curve,stage):
        recorder.anchor_knots=curve(curve.x)
        phase='approach' if stage=='CONTACT' else 'normal'
        times=curve.x
        reference=prepare_reference(times,curve(times),velocities_rad_s=curve.derivative(1)(times),
            accelerations_rad_s2=curve.derivative(2)(times),phase=phase)
        retain_velocity(constrain(reference))
        report['stages'].append(dict(stage=stage,reference_duration_s=reference['duration_s'],
            source_duration_s=reference['source_duration_s'],phase=phase))
        return np.radians(reference['positions_deg']),reference['duration_s']
    def joint_target(name,stage):
        if use_moveit:
            rows,result=bridge().plan(r.q,[0.,0.,0.],[0.,0.,0.,1.],'PICK_'+stage,joint_goal=np.asarray(waypoints[name]['q_rad']))
            grid,duration=moveit_reference(rows,result,stage,max(.02,result.get('duration_s',1.)))
            r.execute(grid,stage)
            return
        q0=r.q.copy();q1=np.array(waypoints[name]['q_rad']);zero=np.zeros((2,6))
        reference=prepare_reference([0,1],np.array([q0,q1]),velocities_rad_s=zero,
            accelerations_rad_s2=zero,phase='normal')
        retain_velocity(constrain(reference))
        grid=np.radians(reference['positions_deg'])
        recorder.anchor_knots=np.array([q0,q1])
        # Geometric validation is independent of the unchanged execution clock.
        r.execute(grid,stage)
        report['stages'].append(dict(stage=stage,reference_duration_s=reference['duration_s'],
            exact_taught_q_rad=q1.tolist(),phase='normal'))
    try:
        if not r.validate(r.q):raise RuntimeError('MEASURED_START: CAD '+str(r.collision.last_hits))
        with stage_clock('observation'):
            joint_target('observation','OBSERVATION')
        contact=np.array(grasp['T_world_tcp'])
        geometric=np.array(grasp.get('T_world_tcp_geometric',grasp['T_world_tcp']))
        top=geometric[:3,3];quat=Rotation.from_matrix(contact[:3,:3]).as_quat()
        normal=-contact[:3,2]
        with stage_clock('precontact'):
            r.move([(top+normal*.10,quat)],'PRECONTACT',3.,reference_transform=retime)
        with stage_clock('contact'):
            r.move([(contact[:3,3],quat)],'CONTACT',1.,reference_transform=retime)
        tcp=r.state.body_q.numpy()[r.tcp];rotation=Rotation.from_quat(tcp[3:])
        r.w.grip_offset=rotation.inv().apply(box[:3,3]-tcp[:3])
        r.w.grip_rot=rotation.inv()*Rotation.from_matrix(box[:3,:3]);r.w.held=body
        r.frame(r.q,'ESTIMATED_ATTACHMENT_FOR_PLANNING_ONLY')
        with stage_clock('vertical_lift'):
            r.move([(top+[0,0,.20],quat)],'VERTICAL_CLEARANCE',2.,reference_transform=retime)
        with stage_clock('taught_lift'):
            joint_target('post_pick_lift','TAUGHT_LIFT')
        if profile['handoff_waypoint']=='container_entry':
            with stage_clock('taught_entry'):
                joint_target('container_entry','TAUGHT_ENTRY')
        report.update(success=True,end_q_rad=r.q.tolist(),
            planned_attachment=dict(offset_m=r.w.grip_offset.tolist(),rotation_xyzw=r.w.grip_rot.as_quat().tolist(),source='Deploy pick observed OBB attachment hypothesis; not measured seal'),
            T_tcp_box_estimate=grasp['T_tcp_box_estimated'],
            reference_duration_s=r.simtime[-1],actual_events_not_performed=['contact','vacuum_on','seal','lift','entry'])
    except Exception as exc:
        report['error']=f'{type(exc).__name__}: {exc}'
        report['last_stage']=r.stages[-1]
        report['collision_pairs']=r.collision.last_hits
    finally:
        report['wall_s']=time.monotonic()-began
        report['preparation_backend']='sparse_geometric_CAD_batch_CPU_FK_dense_reference_unchanged'
        report['preparation_timing_s']=recorder.timing
        report['runtime_initialization_s']=initialization_s
        report['runtime_reuse']=reuse
        report['planner_backend']='moveit' if use_moveit else 'custom'
        if use_moveit and hasattr(r,'moveit_bridge'):
            report['moveit_fk_parity']=r.moveit_bridge.fk_parity
            report['moveit_calls']=r.moveit_bridge.calls
        report['compute_actions']=partition(report['wall_s']-initialization_s,stage_timing)
        report['cartesian_generation_events']=r.events
        report['cad_validated_reference_points']=recorder.validated_points
        report['dense_reference_points']=recorder.reference_points
        report['geometric_sampling']=recorder.sampling
        np.savez_compressed(a.output/'reference.npz',joint_q=np.array(r.qs),times_s=np.array(r.simtime),
            joint_qd=np.array([velocity_rows.get(i,np.zeros(6)) for i in range(len(r.qs))]),
            stage=np.array(r.stages),body_q=np.array(r.history),body_labels=np.array(r.model.body_label))
        (a.output/'result.json').write_text(json.dumps(report,indent=2,default=serial))
    print(json.dumps(report,default=serial))


if __name__=='__main__':main()
