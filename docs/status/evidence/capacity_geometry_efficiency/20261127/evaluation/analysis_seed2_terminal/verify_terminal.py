#!/usr/bin/env python3
"""Verify archived identities and independent reproduction; stdlib only."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import zipfile

HERE = Path(__file__).resolve().parent
sha = lambda raw: hashlib.sha256(raw).hexdigest()
capture = json.loads((HERE/'capture.json').read_bytes())
with zipfile.ZipFile(HERE/'payloads.zip') as archive:
    for row in capture['objects']:
        raw = archive.read('objects/'+row['sha256'])
        assert sha(raw) == row['sha256'] and len(raw) == row['bytes']
for row in capture['sources']:
    assert sha((HERE/row['snapshot']).read_bytes()) == row['sha256']
for stem in ('result', 'trace_detail'):
    assert (HERE/(stem+'.json')).read_bytes() == (HERE/(stem+'_reproduced.json')).read_bytes()
result = json.loads((HERE/'result.json').read_bytes())
detail = json.loads((HERE/'trace_detail.json').read_bytes())
driver = json.loads((HERE/'driver_manifest.json').read_bytes())
search = result['search']
assert result['partition']['prepare_request_count'] == 1
assert search['completion']['consumed']['native'] == search['trace_counts']['candidate_scheduled'] == search['native']['local']['request'] == 13
assert search['completion']['consumed']['branches'] == detail['branch_reason_counts']['CARRY_CONNECTION_MISS'] + detail['branch_reason_counts']['ALIGN_CONNECTION_MISS'] == 25
assert Counter(row['reason'] for row in detail['local_terminal']) == {'LOCAL_PATHS_VALID': 13}
assert search['candidate_accounting']['branch_count'] == sum(search['candidate_accounting']['branch_status_counts'].values()) == 587
assert search['prefilters']['local_candidate_prefilter']['records'] + len(detail['prefilter_deferred']) == 357
assert all(row['request'] == row['response'] for row in search['native'].values())
assert search['outstanding_rpc'] == []
assert all(value == 0 for value in detail['first_certificate_basis'].values())
assert result['no_box3_execute_goal']
assert len(driver['completed_boxes']) == 2 and driver['cycle']['index'] == 3
assert result['recovery']['request_count'] == 4 and result['recovery']['all_zero_dispatch']
assert driver['root_terminal']['reason'] == driver['cycle']['reason'] == result['outer_stage']['reason']
verification = dict(status='pass', payload_objects_verified=len(capture['objects']),
    source_snapshots_verified=len(capture['sources']), independent_reproduction='both JSON byte-identical',
    checks=['One request and exact native/candidate accounting', '25 branches reconcile to 23 carry and 2 align misses',
            'Prefilter completed records plus deferred work reconcile', 'All native requests/responses balance',
            'No certificate, outstanding RPC or box3 Execute', 'Four recovery actions have zero dispatch',
            'Root/cycle/stage terminal reasons agree'],
    input_sha256={name:sha((HERE/name).read_bytes()) for name in ('verify_terminal.py','capture.json','result.json','trace_detail.json')})
with (HERE/'verification.json').open('x') as stream:
    json.dump(verification, stream, indent=2)
    stream.write('\n')
print(json.dumps(verification, indent=2))
