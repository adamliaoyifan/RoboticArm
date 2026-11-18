"""Recover receipt-matching build inputs, never label them original runtime capture."""
from pathlib import Path
import hashlib,json,subprocess
workspace=Path.cwd();root=workspace/'docs/status/evidence/final_qualification/20261119'
receipt_path=workspace/'docs/status/evidence/current_three_box_acceptance/20261117/three_box_gpu/build_receipt.json'
receipt=json.loads(receipt_path.read_text());revision=receipt['revision'];target=root/'canonical_recovered_build_sources';target.mkdir(exist_ok=False)
entries={}
for line in subprocess.check_output(['git','ls-tree','-rz',revision,'--','src']).split(b'\0'):
 if not line:continue
 header,path=line.split(b'\t',1);mode,kind,object_id=header.split()
 if kind==b'blob':entries[path.decode()]=object_id
process=subprocess.Popen(['git','cat-file','--batch'],stdin=subprocess.PIPE,stdout=subprocess.PIPE)
rows=[]
try:
 for name,expected in sorted(receipt['source_after'].items()):
  path=Path(name);assert not path.is_absolute() and '..' not in path.parts
  raw=None;origin=None;git_hash=None;current_hash=None
  if name in entries:
   process.stdin.write(entries[name]+b'\n');process.stdin.flush();header=process.stdout.readline().split();size=int(header[2]);candidate=process.stdout.read(size);assert process.stdout.read(1)==b'\n'
   git_hash=hashlib.sha256(candidate).hexdigest()
   if git_hash==expected:raw=candidate;origin='git:'+revision
  if raw is None and (workspace/path).is_file():
   candidate=(workspace/path).read_bytes();current_hash=hashlib.sha256(candidate).hexdigest()
   if current_hash==expected:raw=candidate;origin='current_exact_receipt_bytes'
  if raw is not None:
   destination=target/path;destination.parent.mkdir(parents=True,exist_ok=True);destination.write_bytes(raw)
  rows.append(dict(path=name,receipt_sha256=expected,git_sha256=git_hash,current_sha256=current_hash,recovered=raw is not None,origin=origin))
finally:
 process.stdin.close();process.wait(timeout=10)
result=dict(schema='recovered-build-receipt-inputs-v1',revision=revision,receipt_sha256=hashlib.sha256(receipt_path.read_bytes()).hexdigest(),source_count=len(rows),recovered_count=sum(r['recovered'] for r in rows),missing=[r['path'] for r in rows if not r['recovered']],files=rows,limitations=['Reconstructed verified build-source bytes; absent original runtime archive remains absent.','Build receipt alone does not prove which Python source/install bytes a later historical process loaded.','Current-byte recovery is accepted only by equality to the original receipt SHA-256; no current defaults replace missing inputs.'])
(root/'canonical_recovered_build_sources.json').write_text(json.dumps(result,indent=2)+'\n');print({k:result[k] for k in ['source_count','recovered_count','missing']})
