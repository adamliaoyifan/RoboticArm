"""Hash completed case and diagnostic artifacts; do not rewrite prior manifests."""
import hashlib
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1]
target=root/'final/ARTIFACTS.json'
assert not target.exists()
files={}
for path in sorted(root.rglob('*')):
    if not path.is_file() or '__pycache__' in path.parts or '.pytest_cache' in path.parts:
        continue
    digest=hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):
            digest.update(chunk)
    files[str(path.relative_to(root))]=dict(sha256=digest.hexdigest(),bytes=path.stat().st_size)
with target.open('x') as stream:
    json.dump(dict(schema='capacity-final-artifacts-v1',root=str(root),files=files,
                   excludes=['this manifest','__pycache__','.pytest_cache']),stream,indent=2)
    stream.write('\n')
print(json.dumps(dict(files=len(files),bytes=sum(x['bytes'] for x in files.values()),
                      manifest_sha256=hashlib.sha256(target.read_bytes()).hexdigest())))
