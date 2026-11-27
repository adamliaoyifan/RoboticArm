import json,importlib.util,hashlib
from pathlib import Path
from collections import Counter
HERE=Path(__file__).resolve().parent
base=HERE.parents[1]
s=importlib.util.spec_from_file_location('campaign',base/'engineering/campaign_report.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
b=json.loads((base/'contract/dispatch_bundle.json').read_text());e=m.Evidence(b['workspace']);c=json.loads((HERE/'capture.json').read_text())
from luggage_msgs.srv import PrepareJointOperationV2
r=e.record(HERE,c['response'],PrepareJointOperationV2.Response);t=json.loads(r.trace_json)
(HERE/'trace.json').write_text(json.dumps(t,indent=2)+'\n')
counts=Counter(x[0] for x in t)
print('RESPONSE',r.success,r.reason,'tags',dict(counts))
for tag in ('search_completion','candidate_accounting','outstanding_rpc_at_response','search_finished','request','admission','candidate_prefilter_rejected','candidate_prefilter_deferred','candidate_scheduled','local_solution','local_paths','connection','carry_connection','certification','timing_interval'):
 rows=[x for x in t if x[0]==tag]
 if not rows:continue
 if tag=='candidate_accounting':
  print(tag,{k:v for k,v in rows[0][1].items() if k not in ('positions','poses','branches')}); print('candidate_accounting examples',[(k,list(v.items())[:2] if isinstance(v,dict) else v[:2]) for k,v in rows[0][1].items() if k in ('positions','poses','branches')])
 else: print(tag,rows[:2])
print('tag examples',[(tag,next(x for x in t if x[0]==tag)) for tag in counts if counts[tag]<6 and tag not in ('candidate_accounting','search_completion')])
j=Path(c['run'])/'runtime/prepare/boundaries.jsonl';raw=j.read_bytes()
rows=[json.loads(line) for line in raw.splitlines()]
selected=[x for x in rows if c['request']['wall_monotonic']<=x['monotonic_ns']/1e9<=c['response']['wall_monotonic']]
q=HERE/'prepare_boundaries_terminal.jsonl';q.write_text(''.join(json.dumps(x)+'\n' for x in selected))
print('journal',len(selected),dict(Counter(x['boundary'] for x in selected)))
print('journal examples',selected[:4])
(HERE/'journal_capture.json').write_text(json.dumps(dict(source=str(j),source_sha256=hashlib.sha256(raw).hexdigest(),snapshot=str(q),snapshot_sha256=hashlib.sha256(q.read_bytes()).hexdigest(),window=[c['request']['wall_monotonic'],c['response']['wall_monotonic']]),indent=2)+'\n')
