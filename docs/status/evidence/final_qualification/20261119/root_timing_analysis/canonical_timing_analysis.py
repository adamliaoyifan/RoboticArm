import sys,json,pathlib,gzip,hashlib
sys.path.insert(0,'scripts/production')
from packing_diagnosis.evidence import driver_message,raw_record
from packing_diagnosis.replay import trajectory_summary
p=pathlib.Path('docs/status/evidence/current_three_box_acceptance/20261117/three_box_gpu')
e=pathlib.Path('docs/status/evidence/final_qualification/20261119')
proof=json.loads((e/'canonical_critical_wire_identity.json').read_text()); assert proof['complete']
d=json.loads((p/'driver/manifest.json').read_text()); result={'schema':'original-three-box-timing-rejudgment-v1','run':str(p),'wire_identity_proof_sha256':hashlib.sha256((e/'canonical_critical_wire_identity.json').read_bytes()).hexdigest(),'analysis_script_sha256':hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest(),'revision':json.loads((p/'manifest.json').read_text())['revision'],'preparation':[],'execution':[],'driver_stages':d['stages'],'limitations':['Original runtime_sources.tar.gz is absent; no historical candidate-kernel replay is claimed.','Original execution journal lacks host monotonic stamps/dispatch records and passive joints/RTF; ROS-stage durations cannot be converted to exact host subintervals.','Recorded final trajectory duration is time-parameterization output; optimizer runtime is separate.']}
for r in d['records']:
 if r['file'].endswith('_prepare_response.cdr'):
  m=driver_message(p,r); trace=json.loads(m.trace_json); times={}
  for t in trace:
   if t[0]=='timing':times[t[1]+'/'+t[2]]=times.get(t[1]+'/'+t[2],0)+t[3]
  result['preparation'].append(dict(file=r['file'],sha256=r['sha256'],success=m.success,elapsed_s=m.elapsed_s,plan_digest=m.plan.plan_digest,timings_s=times,legs=trajectory_summary(m.plan)))
for folder in sorted((p/'runtime/execution').iterdir()):
 m=json.loads((folder/'manifest.json').read_text());stages=[];motion=[]
 for row in m['records']:
  if row['file'].endswith('_stage.json.gz'):
   stages.append(dict(file=row['file'],sha256=row['sha256'],**json.loads(raw_record(folder,row))))
  elif row['file'].endswith('_motion_goal.gz') or row['file'].endswith('_observation_motion_goal.gz'):
   from packing_diagnosis.evidence import decode
   from moveit_msgs.action import ExecuteTrajectory
   g=decode(raw_record(folder,row),ExecuteTrajectory.Goal).trajectory.joint_trajectory
   motion.append(dict(file=row['file'],sha256=row['sha256'],planned_duration_s=g.points[-1].time_from_start.sec+g.points[-1].time_from_start.nanosec/1e9,joint_names=list(g.joint_names),point_count=len(g.points)))
 intervals=[dict(stage=a['stage'],index=a['index'],next_stage=b['stage'],next_index=b['index'],ros_s=(b['ros_stamp_ns']-a['ros_stamp_ns'])/1e9) for a,b in zip(stages,stages[1:])]
 outcomes=[];observations=[]
 for row in m['records']:
  if row['file'].endswith(('_strict_motion_outcome.json.gz','_explore_motion_outcome.json.gz')):
   outcomes.append(dict(file=row['file'],sha256=row['sha256'],**json.loads(raw_record(folder,row))))
  if row['file'].endswith(('_observed_release.json.gz','_explore_view_observation.json.gz')):
   v=json.loads(raw_record(folder,row));observations.append(dict(file=row['file'],sha256=row['sha256'],source=v.get('source'),accepted=v.get('accepted'),coverage=v.get('coverage',{}).get('observed_ratio'),view=v.get('view'),release_stamp_ns=v.get('release_stamp_ns')))
 result['execution'].append(dict(directory=folder.name,stages=stages,intervals=intervals,motion_goals=motion,outcomes=outcomes,observations=observations))
(e/'canonical_timing_rejudgment.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
for i,(prep,exe) in enumerate(zip(result['preparation'],result['execution']),1):
 print('box',i,'prepare',prep['elapsed_s'],'timings',prep['timings_s'])
 print('legs',[(v['name'],v['duration_s'],v['point_count']) for v in prep['legs']]);print('stages',exe['intervals'])
