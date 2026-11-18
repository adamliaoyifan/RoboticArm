"""Independent offline motion ledger; measured feedback never changes a verdict."""
import argparse,gzip,hashlib,json,math
from pathlib import Path

def analyze(timing_path,output):
    timing=json.loads(timing_path.read_text());run=Path(timing['run']);trace=run/'metrics/trace.jsonl.gz'
    windows=[]
    for box,execution in enumerate(timing['execution'],1):
        for i,motion in enumerate(execution['motions']):
            if motion.get('end_host_ns') is None:continue
            windows.append(dict(box=box,motion_index=i,role=['align','pick_contact','pick_lift','carry','place_release','place_retreat'][i] if i<6 else 'post_place_view',**motion,joint_samples=0,joint_travel_rad={},fjt_samples=0,resource_samples=0))
    previous={};identities=[]
    with gzip.open(trace,'rt') as stream:
        for line in stream:
            row=json.loads(line);host=row['monotonic_ns']
            if row['kind']=='loaded_control_library':identities.append(row)
            for index,w in enumerate(windows):
                if not w['start_host_ns']<=host<=w['end_host_ns']:continue
                if row['kind']=='joints':
                    if w['joint_samples']==0:w.update(first_joint_host_ns=host,first_joint_ros_ns=row['stamp_ns'])
                    else:
                        old=previous[index];w['max_joint_host_gap_s']=max(w.get('max_joint_host_gap_s',0),(host-old['monotonic_ns'])/1e9)
                        positions=dict(zip(row['names'],row['positions']))
                        for name,value in zip(old['names'],old['positions']):
                            new=positions.get(name)
                            if isinstance(value,(int,float)) and isinstance(new,(int,float)) and math.isfinite(value) and math.isfinite(new):
                                w['joint_travel_rad'][name]=w['joint_travel_rad'].get(name,0)+abs(new-value)
                    w.update(joint_samples=w['joint_samples']+1,last_joint_host_ns=host,last_joint_ros_ns=row['stamp_ns']);previous[index]=row
                elif row['kind']=='fjt_feedback' and row['goal_uuid'] in w.get('fjt_goal_uuids',[]):
                    if not w['fjt_samples']:w.update(first_fjt_host_ns=host,first_fjt_ros_ns=row['stamp_ns'])
                    w.update(fjt_samples=w['fjt_samples']+1,last_fjt_host_ns=host,last_fjt_ros_ns=row['stamp_ns'],last_fjt_desired_time_ns=row['desired_time_ns'])
                elif row['kind']=='resources':
                    w['resource_samples']+=1
                    for prefix,overwrite in [('first',w['resource_samples']==1),('last',True)]:
                        if overwrite:w[prefix+'_process_cpu_s']={str(p['pid']):dict(name=p['name'],cpu_s=p['cpu_s']) for p in row['processes']}
    for w in windows:
        if w['joint_samples']>1:
            w['observed_joint_rtf']=(w['last_joint_ros_ns']-w['first_joint_ros_ns'])/(w['last_joint_host_ns']-w['first_joint_host_ns'])
            w['observed_joint_span_host_s']=(w['last_joint_host_ns']-w['first_joint_host_ns'])/1e9
        if w['resource_samples']>1:
            first=w.pop('first_process_cpu_s');last=w.pop('last_process_cpu_s')
            w['sampled_process_cpu_delta_s']=[dict(pid=int(pid),name=p['name'],cpu_s=p['cpu_s']-first[pid]['cpu_s']) for pid,p in last.items() if pid in first]
        if w.get('observed_joint_rtf',0)>0:w['planned_duration_at_observed_rtf_host_s']=w['planned_duration_s']/w['observed_joint_rtf']
    result=dict(schema='observed-motion-diagnostic-v1',run=str(run),timing_report_sha256=hashlib.sha256(timing_path.read_bytes()).hexdigest(),trace_sha256=hashlib.sha256(trace.read_bytes()).hexdigest(),analysis_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),mapped_control_libraries=identities,motions=windows,limitations=['Dispatch-to-terminal includes action overhead; feedback intervals do not prove exact controller start/stop.','RTF is endpoint ROS-stamp/host-span ratio of actual JointState samples within each motion.','Joint travel sums raw named positions without angle wrapping; no geometric shortcut is proposed.','MoveIt-to-FJT join retains the original unique temporal/name scope, not protocol identity.','Process CPU deltas use only observed PIDs present in both resource samples.'])
    output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    for w in windows:
        if w['role']=='carry':print(w['box'],w['planned_duration_s'],w.get('actual_host_s'),w.get('observed_joint_rtf'),w['joint_travel_rad'].get('elfin_joint6'))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--timing',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();analyze(a.timing,a.output)
