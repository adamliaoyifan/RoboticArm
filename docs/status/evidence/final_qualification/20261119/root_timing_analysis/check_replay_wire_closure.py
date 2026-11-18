"""Compare consumed custom IDL closure with original receipted source bytes."""
from pathlib import Path
import hashlib,json,re
root=Path('docs/status/evidence/final_qualification/20261119');recovered=root/'canonical_recovered_build_sources';receipt=json.loads(Path('docs/status/evidence/current_three_box_acceptance/20261117/three_box_gpu/build_receipt.json').read_text())
queue=[('luggage_msgs','srv',name) for name in ['PrepareJointOperationV2','EvaluateFrozenSuctionV2','CheckGraspLocalPaths','PlanSnapshotJointPathV2','RefineSnapshotToolTargetV2','ValidateRouteV2']]+[('luggage_msgs','action','ExecuteJointOperationV2'),('luggage_msgs','msg','SuctionTopDomainV2')]+[('uld_occ_observer','srv',name) for name in ['GetSnapshot','ReadSurface','ReadCells']]
roots=list(queue);seen=set();rows=[]
def normalized(raw):return '\n'.join(' '.join(line.split('#',1)[0].split()) for line in raw.decode().splitlines() if line.split('#',1)[0].strip())
while queue:
 package,kind,name=queue.pop()
 if (package,kind,name) in seen:continue
 seen.add((package,kind,name));relative=Path('src')/package/kind/(name+'.'+kind);original=(recovered/relative).read_bytes();current=relative.read_bytes() if relative.is_file() else None
 digest=hashlib.sha256(original).hexdigest();assert digest==receipt['source_after'][str(relative)]
 same=current is not None and normalized(original)==normalized(current)
 rows.append(dict(path=str(relative),receipt_sha256=digest,current_sha256=hashlib.sha256(current).hexdigest() if current else None,normalized_declarations_match=same))
 for line in normalized(original).splitlines():
  t=line.split()[0].split('[',1)[0];parts=t.split('/')
  if len(parts)==2 and parts[0] in ('luggage_msgs','uld_occ_observer'):queue.append((parts[0],'msg',parts[1]))
  elif len(parts)==3 and parts[0] in ('luggage_msgs','uld_occ_observer'):queue.append(tuple(parts))
result=dict(schema='consumed-replay-wire-closure-v1',roots=roots,files=rows,complete=all(r['normalized_declarations_match'] for r in rows),scope='Only actually consumed custom messages/services/actions and their transitive fields; standard Humble types use the same captured distribution, no source-kernel identity inferred.')
(root/'canonical_replay_wire_identity.json').write_text(json.dumps(result,indent=2)+'\n');print(len(rows),result['complete']);print([r['path'] for r in rows if not r['normalized_declarations_match']])
