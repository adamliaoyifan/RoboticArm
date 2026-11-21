"""Compare finite archived edge outcomes and path cost without rate claims."""
import argparse,collections,gzip,json,math,re
from pathlib import Path
from rclpy.serialization import deserialize_message as dec
from luggage_msgs.srv import PlanSnapshotJointPathV2 as S
p=argparse.ArgumentParser();p.add_argument('--matrix',default='native_final03');p.add_argument('--output',default='final_path_comparison.json');args=p.parse_args()
r=Path('docs/status/evidence/g11_connection_repair/20261121');base=Path('docs/status/evidence/g10_local_check_repair/20261121/claude_eval/coverage1/runtime/prepare');d=json.loads((r/args.matrix/'manifest.json').read_text());old=json.loads((r/'archived_connection_census.json').read_text())['calls'];stats=[];groups=collections.defaultdict(dict)
for c in d['calls']:
 i=c['index'];q=dec((r/args.matrix/f'{i:02d}_request.cdr').read_bytes(),S.Request);s=dec((r/args.matrix/f'{i:02d}_response.cdr').read_bytes(),S.Response);o=dec(gzip.decompress((base/old[i]['response_file']).read_bytes()),S.Response)
 def cost(res):
  rows=[tuple(p.positions) for p in res.geometric_path.points];return dict(points=len(rows),joint_length_rad=sum(math.sqrt(sum((a-b)**2 for a,b in zip(left,right))) for left,right in zip(rows,rows[1:])))
 stats.append(dict(index=i,request_id=q.request_id,budget_s=q.budget_s,old_reason=o.reason,new_reason=s.reason,old_elapsed_s=o.elapsed_s,new_elapsed_s=s.elapsed_s,old_path=cost(o),new_path=cost(s),direct_result=c['diagnostics']['direct_result']))
 if s.success:
  match=re.match(r'(.*):edge:(\d+)(?::nominal)?$',q.request_id)
  if match:groups[match[1]][int(match[2])]=dict(index=i,start=list(map(float,q.start_joints)),goal=list(map(float,q.goal_joints)),scene=q.scene_sha256)
chains=[]
for tag,edges in groups.items():
 if set(edges)=={0,1,2,3}:chains.append(dict(tag=tag,indices=[edges[i]['index'] for i in range(4)],exact_join=all(edges[i]['goal']==edges[i+1]['start'] and edges[i]['scene']==edges[i+1]['scene'] for i in range(3))))
(r/args.output).write_text(json.dumps(dict(paths=stats,complete_archived_aperture_chains=chains,reliability='not_estimated; finite matched edge comparison, native stochastic stream and live load differ; no whole-cycle speed claim'),indent=2)+'\n')
print('results',collections.Counter(c['reason'] for c in d['calls']),'complete aperture chains',len(chains))
