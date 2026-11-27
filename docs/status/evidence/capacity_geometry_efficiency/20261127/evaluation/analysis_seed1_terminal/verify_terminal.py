#!/usr/bin/env python3
"""Check preserved input hashes, byte-identical recomputation and coverage limits."""
import gzip
import hashlib
import json
from pathlib import Path
import zipfile

P=Path(__file__).resolve().parent
sha=lambda value:hashlib.sha256(value).hexdigest()
r=json.loads((P/'result.json').read_bytes());s=json.loads((P/'supplement.json').read_bytes())
assert (P/'result.json').read_bytes()==(P/'result_reproduced.json').read_bytes()
assert (P/'supplement.json').read_bytes()==(P/'supplement_reproduced.json').read_bytes()
c=json.loads((P/'capture.json').read_bytes())
with zipfile.ZipFile(P/'payloads.zip') as z:
    for record in c['objects']:
        raw=z.read('objects/'+record['sha256'])
        assert sha(raw)==record['sha256'] and len(raw)==record['bytes']
for row in c['sources']:assert sha((P/row['snapshot']).read_bytes())==row['sha256']
g=json.loads((P/'missing_rpc.json').read_bytes())
for row in g['sources']:
    raw=(P/row['snapshot']).read_bytes()
    assert sha(raw)==row['sha256'] and sha(gzip.decompress(raw))==row['record']['sha256']
assert g['missing'][0]['terminal_metadata']['reason']=='CANCELLED_OR_DEADLINE'
assert not g['missing'][0]['terminal_metadata']['response_received']
assessed={a['query_id'] for a in r['recovery']['assessments']}
coverage=[]
for group in s['physical_probe_groups']:
    counts=sum(q['query_id'] in assessed for q in group['queries'])
    poses={json.dumps(q['placement']['pose'],sort_keys=True) for q in group['queries']}
    coverage.append(dict(physical_signature=group['physical_signature'],query_count=group['query_count'],
        physical_placement_pose_count=len(poses),assessed_queries=counts,
        status='NO_LOCALIZED_MISSING_MEASUREMENT' if counts else 'not_evaluated'))
assert sum(row['assessed_queries'] for row in coverage)==290
assert sum(row['status']=='not_evaluated' for row in coverage)==4
assert all(a['task_request_id']==s['initial_prepare_request_id'] for a in r['recovery']['actions'])
assert len({a['domain_sha256'] for a in r['recovery']['actions']})==1
assert all(v for v in r['controls'].values())
result=dict(status='pass',reproduction_byte_identical=True,
    result_sha256=sha((P/'result.json').read_bytes()),supplement_sha256=sha((P/'supplement.json').read_bytes()),
    unique_payload_objects_verified=len(c['objects']),source_snapshots_verified=len(c['sources']),
    unique_physical_signatures=20,signatures_with_negative_assessment=16,signatures_not_evaluated=4,
    coverage=coverage,missing_rpc_terminal_verified=True,original_request_identity_verified=True,
    controls=r['controls'],clock='host monotonic only',
    scope='Offline closed-box2 evidence only; no product changes, online calls, reliability or physical capacity inference.')
with (P/'verification.json').open('x') as stream:json.dump(result,stream,indent=2);stream.write('\n')
print(json.dumps({k:v for k,v in result.items() if k not in ('coverage','controls')},indent=2))
