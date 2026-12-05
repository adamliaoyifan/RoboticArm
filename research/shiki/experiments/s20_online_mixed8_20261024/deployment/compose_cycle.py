"""Bind observed pick/place references to explicit, unperformed hardware events.

This portable adapter never connects to a controller or commits predicted boxes.
It uses the existing ServoJ resampler without smoothing across vacuum events.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np


def planner_backend(pick_report, place_report=None):
    backend=pick_report.get('planner_backend','custom')
    if place_report is not None:
        placed_backend=place_report.get('placement_meta',{}).get('planner_backend','custom')
        if backend != placed_backend:
            raise ValueError('Pick and place must use the same planner backend')
    return backend


def validate_moveit_stream(source_q_deg, source_times, points, speed_cap, acceleration_cap):
    """Check the actual exported stream, including its stopped event boundaries."""
    source=np.asarray(source_q_deg,float); times=np.asarray(source_times,float)
    stream=np.asarray(points,float);dt=.02
    if (source.ndim!=2 or source.shape[1]!=6 or len(source)<2 or
            times.shape!=(len(source),) or stream.ndim!=2 or stream.shape[1]!=6 or len(stream)<2 or
            not all(np.isfinite(x).all() for x in (source,times,stream))):
        raise ValueError('Invalid MoveIt stream shape or nonfinite reference')
    if abs(times[0])>1e-8 or np.any(np.diff(times)<dt-1e-8):
        raise ValueError('MoveIt source times must retain at least the validated 20 ms spacing')
    if abs((len(stream)-1)*dt-times[-1])>dt+1e-8:
        raise ValueError('MoveIt exported stream duration differs from source')
    sample_times=np.minimum(np.arange(len(stream))*dt,times[-1])
    expected=np.column_stack([np.interp(sample_times,times,source[:,j]) for j in range(6)])
    deviation=float(np.max(np.abs(stream-expected)))
    if deviation>1e-6 or not np.allclose(stream[[0,-1]],source[[0,-1]],atol=1e-6,rtol=0):
        raise ValueError('MoveIt stream does not preserve the validated source polyline')
    velocity=np.diff(stream,axis=0)/dt
    acceleration=np.diff(np.vstack([np.zeros((1,6)),velocity,np.zeros((1,6))]),axis=0)/dt
    speed=float(np.max(np.abs(velocity)));accel=float(np.max(np.abs(acceleration)))
    if speed>speed_cap+1e-4 or accel>acceleration_cap+1e-4:
        raise ValueError(f'MoveIt stream rate limits exceeded: {speed:.6f} deg/s, {accel:.6f} deg/s^2')
    return dict(source_polyline_max_error_deg=deviation,max_speed_deg_s=speed,
                max_acceleration_deg_s2=accel,stopped_event_boundaries_checked=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pick',type=Path,required=True)
    p.add_argument('--place',type=Path,help='Omit to prepare only contact/vacuum/lift/entry')
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    pick_report=json.loads((a.pick/'result.json').read_text())
    place=json.loads((a.place/'result.json').read_text()) if a.place else None
    backend=planner_backend(pick_report,place)
    request=json.loads((a.place/'request.json').read_text()) if a.place else None
    observation=json.loads(Path(pick_report['observation']).read_text())
    if not pick_report['success'] or place is not None and not place['success']:
        raise ValueError('Both input planners must have succeeded')
    if place is not None and Path(pick_report['observation']).resolve()!=Path(place['observation_source']).resolve():
        raise ValueError('Pick and place must use the same current observation')
    if place is not None and Path(pick_report['site_urdf']).resolve()!=Path(place['site_urdf']).resolve():
        raise ValueError('Pick and place must use the same robot model')
    pick=np.load(a.pick/'reference.npz',allow_pickle=False)
    q=pick['joint_q'];t=pick['times_s'];stages=pick['stage']
    qd=pick['joint_qd'] if 'joint_qd' in pick else None
    if place is not None and not np.allclose(q[-1],place['joint_q'][0],rtol=0,atol=1e-10):
        raise ValueError('Pick/place handoff references do not join')
    root=Path(__file__).resolve().parents[3]
    sys.path.insert(0,str(root/'reproductions/ludan_greedy_20261023/deployment_ws/src/elfin_trajectory_executor'))
    from elfin_trajectory_executor.servo_j import fjt_to_servo_j_deg
    attach=np.flatnonzero(stages=='ESTIMATED_ATTACHMENT_FOR_PLANNING_ONLY')
    if len(attach)!=1:
        raise ValueError('Expected one attachment planning marker')
    contact=int(attach[0])-1
    a.output.mkdir(parents=True,exist_ok=False)
    operations=[]
    def motion(name,positions,times,velocities=None,labels=None):
        positions=np.asarray(positions);times=np.asarray(times)-times[0]
        points,error=fjt_to_servo_j_deg(positions.tolist(),times.tolist(),dt_s=.02)
        if error:raise ValueError(error)
        validation=None
        if backend=='moveit':
            caps=(12.,10.) if name in ('observe_and_contact','lift_and_entry') else (25.,50.)
            validation=validate_moveit_stream(np.degrees(positions),times,points,*caps)
        filename=name+'.json'
        payload=dict(period_s=.02,positions_deg=points)
        if labels is not None:
            payload['source_stages']=[str(s) for s in labels]
            payload['source_times_s']=times.tolist()
            payload['source_positions_deg']=np.degrees(positions).tolist()
        if velocities is not None:
            sample_times=np.minimum(np.arange(len(points))*.02,times[-1])
            velocities=np.asarray(velocities)
            payload['velocities_deg_s']=np.degrees(np.column_stack([
                np.interp(sample_times,times,velocities[:,axis]) for axis in range(6)])).tolist()
            payload['velocity_source']='analytic_source_curve'
        (a.output/filename).write_text(json.dumps(payload))
        operations.append(dict(type='servoj',name=name,reference=filename,
            duration_s=float(times[-1]),execution_completed=False))
        if validation is not None:operations[-1]['moveit_stream_validation']=validation
    motion('observe_and_contact',q[:contact+1],t[:contact+1],None if qd is None else qd[:contact+1],stages[:contact+1])
    operations.append(dict(type='vacuum_on_and_confirm',completed=False,
        note='Requires actual valve operation and verified holding evidence; no simulated ACK'))
    motion('lift_and_entry',q[contact:],t[contact:],None if qd is None else qd[contact:],stages[contact:])
    if place is None:
        result=dict(scope='Pick portion only, no place or occupancy commit',operations=operations,
            planner_backend=backend,
            source_pick=str(a.pick),motion_sent=False,io_written=False,hardware_cycle_completed=False)
        (a.output/'cycle.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(dict(output=str(a.output),scope=result['scope'])));return
    release=int(place['release_frame_index'])
    pq=np.asarray(place['joint_q']);pt=np.asarray(place['times'])
    profile=json.loads(Path(__file__).with_name('servoj_speed_profile.json').read_text())
    # Place-worker timing is separate from pick's phase-based retimer.
    pt=(pt-pt[0])*profile.get('place_reference_time_scale',1.0)
    operations.append(dict(type='bind_async_result',scene_version=place['scene_version'],
        completed=False,note='Bind current measured entry, attachment and committed scene'))
    motion('place',pq[:release+1],pt[:release+1],labels=place['stages'][:release+1])
    operations.append(dict(type='release_and_confirm_vacuum_off',completed=False,
        note='Actual release IO; released pose follows the planned-pose assumption'))
    return_scale=profile.get('return_reference_time_scale',profile.get('place_reference_time_scale',1.0))
    empty_times=(np.asarray(place['times'])[release:]-place['times'][release])*return_scale
    motion('empty_return',pq[release:],empty_times,labels=place['stages'][release:])
    operations.append(dict(type='commit_planned_occupancy',completed=False,
        predicted_occupied=place['predicted_occupied'],
        predicted_release_world_pose=place['predicted_release_world_pose'],
        note='User-authorized assumption: released pose equals planned pose, not observed settling'))
    prefix_catalog=place.get('committed_catalog',[])
    if len(prefix_catalog)!=request['source_index']:
        raise ValueError('Missing size catalog for the committed prefix')
    committed_dimensions=(place['design_dimensions_m'] if place.get('nominal_planning_model') else
                          observation['fitted']['dimensions_m'])
    if pick_report.get('nominal_planning_model'):
        if not np.allclose(pick_report['planning_box_dimensions_m'],committed_dimensions,rtol=0,atol=1e-9):
            raise ValueError('Pick/place nominal box dimensions do not agree')
    next_scene=dict(scene_version=str(request['scene_version'])+'-placed-'+str(request['source_index']+1),
        catalog=prefix_catalog+[committed_dimensions],
        latest_nominal_planning_model=place.get('nominal_planning_model'),
        occupied=request['occupied']+[place['predicted_occupied']],
        placed_world_poses=dict(request['placed_world_poses']),
        occupancy_source='planned_release_pose_assumption',
        released_pose_observed=False,physical_settling_verified=False)
    # Preserve the worker's B1/B2 prefix keys (also normalize legacy numeric keys).
    if set(next_scene['placed_world_poses'])=={str(i) for i in range(request['source_index'])}:
        next_scene['placed_world_poses']={f'B{int(k)+1}':v
            for k,v in next_scene['placed_world_poses'].items()}
    next_scene['placed_world_poses'][place['predicted_occupied']['id']]=place['predicted_release_world_pose']
    result=dict(scope=__doc__,task_mode=pick_report.get('task_mode','upright'),handoff_waypoint=pick_report.get('handoff_waypoint','container_entry'),operations=operations,source_pick=str(a.pick),source_place=str(a.place),
        planner_backend=backend,
        motion_sent=False,io_written=False,hardware_cycle_completed=False,
        backend='Existing classmate ServoJ resampler; official SDK execution not started',
        source_place_compute_s=place['compute_s'],
        source_place_initialization_s=place['initialization_s'],
        reference_motion_s=sum(op.get('duration_s',0) for op in operations),
        actual_async_overlap_measured=False)
    result['next_scene_after_execution']=next_scene
    (a.output/'next_scene_preview.json').write_text(json.dumps(next_scene,indent=2))
    (a.output/'cycle.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
