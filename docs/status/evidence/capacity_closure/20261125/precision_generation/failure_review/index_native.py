from pathlib import Path
import sys,json
from collections import Counter
sys.path.insert(0,'/home/adamliao/.cache/elfin-capacity-precision-20261126/scripts/production')
from packing_diagnosis.evidence import raw_record,decode
from luggage_msgs.srv import CheckGraspLocalPaths,PlanSnapshotJointPathV2,ValidateRouteV2
r=Path(__file__).resolve().parent;run=r.parent/'evaluation/original3';directory=run/'runtime/prepare'
trace=json.loads((r/'box3_trace.json').read_text());candidate=[v[1] for v in trace if v[0]=='candidate_scheduled'][-1]
rows=[json.loads(l) for l in (directory/'boundaries.jsonl').read_text().splitlines()]
result=[]
for x in rows:
 kind=x['boundary'];service=CheckGraspLocalPaths if kind in ('local_request','local_response') else PlanSnapshotJointPathV2 if kind in ('connection_request','connection_response') else ValidateRouteV2 if kind in ('certification_request','certification_response') else None
 if service is None or not kind.endswith(('request','response')):continue
 m=decode(raw_record(directory,x),service.Request if kind.endswith('request') else service.Response)
 if candidate not in m.request_id:continue
 item=dict(file=x['file'],kind=kind,request_id=m.request_id)
 if kind.endswith('response'):item.update(reason=m.reason if hasattr(m,'reason') else m.detail)
 result.append(item)
(r/'native_index.json').write_text(json.dumps(dict(candidate=candidate,rows=result),indent=2)+'\n')
for x in result:print(x)
