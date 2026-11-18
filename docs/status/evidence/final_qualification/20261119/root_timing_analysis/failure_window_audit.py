"""Read-only measured bag coverage against the actual refused-stage endpoint."""
import argparse,gzip,json,sqlite3,hashlib
from pathlib import Path

def audit(run,out):
 driver=json.loads((run/'driver/manifest.json').read_text());stages=[s for s in driver['stages'] if s.get('outcome')=='refused']
 if not stages:raise ValueError('NO_REFUSED_STAGE')
 failure=stages[-1];host=int((failure['begin']+failure['elapsed_s'])*1e9);before=None;after=None
 with gzip.open(run/'metrics/trace.jsonl.gz','rt') as stream:
  for line in stream:
   row=json.loads(line)
   if row.get('kind')!='joints':continue
   stamp=row['monotonic_ns']
   if stamp<=host:before=row
   elif before is not None:after=row;break
 if before is None or after is None:raise ValueError('FAILURE_CLOCK_BRACKET_UNAVAILABLE')
 lower=before['stamp_ns'];upper=after['stamp_ns'];topics={}
 for p in (run/'sensor_window').glob('*.db3'):
  db=sqlite3.connect('file:'+str(p.resolve())+'?mode=ro',uri=True)
  for name,count,start,end in db.execute('select topics.name,count(*),min(timestamp),max(timestamp) from messages join topics on messages.topic_id=topics.id group by topics.id'):
   row=topics.setdefault(name,dict(messages=0,start_ns=start,end_ns=end));row.update(messages=row['messages']+count,start_ns=min(row['start_ns'],start),end_ns=max(row['end_ns'],end))
  db.close()
 required=['/camera/color/image_raw','/camera/depth/image_raw','/camera/depth/camera_info','/joint_states','/tf']
 for name,row in topics.items():row.update(pre_failure_lower_bound_s=(lower-row['start_ns'])/1e9,post_failure_lower_bound_s=(row['end_ns']-upper)/1e9)
 missing=[name for name in required if name not in topics or topics[name]['pre_failure_lower_bound_s']<10 or topics[name]['post_failure_lower_bound_s']<5]
 result=dict(scope='read-only actual sensor bag coverage; no verdict overwrite',run=str(run),failure_stage=failure,clock_bracket_host_gap_s=(after['monotonic_ns']-before['monotonic_ns'])/1e9,failure_sim_bracket_ns=[lower,upper],minimum_pre_s=10,minimum_post_s=5,required_topics=required,coverage_pass=not missing,insufficient=missing,topics=topics,analysis_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
 out.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:result[k] for k in ('run','coverage_pass','insufficient','failure_sim_bracket_ns')},ensure_ascii=False));print({k:topics[k] for k in required if k in topics})
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();audit(a.run,a.output)
