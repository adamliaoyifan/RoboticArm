"""Bind raw native pairs to control/mode/branch by preserved execution order."""
from pathlib import Path
import json,gzip,hashlib
base=Path(__file__).resolve().parent
run=json.loads((base/'carry_native01/summary.json').read_text())
assert run['comparison_complete']
labels=[dict(mode='control',branch='',request_id=c.get('name'),control=c['name']) for c in run['controls']]
for unit in run['units']:
 labels += [dict(mode=unit['mode'],branch=unit['branch'],request_id=r['request_id'],control='') for r in unit['ik']]
assert len(labels)==964 and len(run['records'])==2*len(labels)
rows=[]
for index,label in enumerate(labels):
 request,response=run['records'][2*index:2*index+2]
 assert request['kind']=='request' and response['kind']=='response'
 assert request['port']==response['port']=='ik' and request['request_id']==response['request_id']
 if label['mode']!='control':assert label['request_id']==request['request_id']
 for item in (request,response):
  raw=(base/'carry_native01'/item['file']).read_bytes()
  assert hashlib.sha256(raw).hexdigest()==item['stored_sha256']
  wire=gzip.decompress(raw);assert len(wire)==item['bytes'] and hashlib.sha256(wire).hexdigest()==item['sha256']
 row=dict(call_index=index,**label,wire_request_id=request['request_id'],request_file=request['file'],response_file=response['file'],
  request_sha256=request['sha256'],response_sha256=response['sha256'])
 rows.append(row)
with (base/'native_call_index.jsonl').open('x') as stream:
 for row in rows:stream.write(json.dumps(row)+'\n')
assert len({(r['mode'],r['branch'],r['wire_request_id']) for r in rows})==len(rows)
print(json.dumps(dict(passed=True,calls=len(rows),response_pairs=len(rows),unique_mode_branch_request=len(rows),prior_generation_calls=1)))
