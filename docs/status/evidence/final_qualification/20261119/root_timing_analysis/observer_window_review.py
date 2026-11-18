"""Review alternate raw-CDR window providers, in their actual host clock."""
import json,hashlib
from pathlib import Path
R=Path('docs/status/evidence/final_qualification/20261119');out=[];required=['/camera/color/image_raw','/camera/depth/image_raw','/camera/depth/camera_info','/joint_states','/tf']
for gen,name in [('claude_g6','capacity-0'),('claude_g6','capacity-1'),('claude_g7','capacity-2')]:
 run=R/gen/name;driver=json.loads((run/'driver/manifest.json').read_text());failure=[s for s in driver['stages'] if s.get('outcome')=='refused'][-1];t=failure['begin']+failure['elapsed_s'];providers=[]
 for path in sorted((run/'driver').glob('observer*/index.jsonl')):
  ranges={}
  for line in path.read_text().splitlines():
   row=json.loads(line);topic=row['topic']
   if topic in required:ranges.setdefault(topic,[]).append(row['monotonic'])
  values={topic:dict(pre_s=t-min(times),post_s=max(times)-t,count=len(times)) for topic,times in ranges.items()}
  providers.append(dict(directory=str(path.parent),topics=values,index_sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
 row=dict(run=str(run),failure_host_s=t,providers=providers,interpretation='The sensor bag is not the only provider; alternate observer rings preserve most of the pre-window. Exact per-topic >=10s is checked separately; do not claim all upstream data absent.')
 out.append(row);print(gen,name,[(Path(p['directory']).name,{k:round(v['pre_s'],4) for k,v in p['topics'].items()}) for p in providers])
(R/'root_timing_analysis/observer_window_review.json').write_text(json.dumps(out,indent=2))
