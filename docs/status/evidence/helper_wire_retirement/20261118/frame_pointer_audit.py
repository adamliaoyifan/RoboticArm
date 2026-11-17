"""Compare changed and missing inventory sources without modifying old proofs."""
from pathlib import Path
import json
import hashlib

root=Path(__file__).resolve().parents[5]
e=root/'docs/status/evidence/helper_wire_retirement/20261118'
inventory=json.loads((e/'originals/docs/architecture/frame_interfaces.json').read_text())
assert (root/'docs/architecture/frame_interfaces.json').read_bytes()==(e/'originals/docs/architecture/frame_interfaces.json').read_bytes()
rows=[]
for row in inventory['interfaces']:
    before={};after={}
    for name in row['sources']:
        original=e/'originals'/name;current=root/name
        before[name]=hashlib.sha256((original if original.is_file() else current).read_bytes()).hexdigest() if original.is_file() or current.is_file() else None
        after[name]=hashlib.sha256(current.read_bytes()).hexdigest() if current.is_file() else None
    proofpath=root/(row.get('runtime_evidence') or 'n/a')
    proof=json.loads(proofpath.read_text()) if proofpath.is_file() else {}
    rows.append(dict(id=row['id'],missing_sources_before=[n for n,v in before.items() if v is None],missing_sources_after=[n for n,v in after.items() if v is None],changed_sources=[n for n,v in before.items() if v!=after[n]],all_row_source_hashes_match_old_proof_before=all(v is not None and proof.get('source_sha256',{}).get(n)==v for n,v in before.items()),all_row_source_hashes_match_old_proof_after=all(v is not None and proof.get('source_sha256',{}).get(n)==v for n,v in after.items())))
assert all(r['missing_sources_before']==r['missing_sources_after'] for r in rows)
(e/'frame_inventory_delta.json').write_text(json.dumps(dict(scope='pointer/source-byte audit only; not runtime re-certification',inventory_unchanged=True,rows=rows),indent=2)+'\n')
print(json.dumps([r for r in rows if r['changed_sources'] or r['missing_sources_after']],indent=2))
