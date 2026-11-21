#!/usr/bin/env python3
"""Hash this bounded evidence tree and verify every retained file, read-only.

Run without arguments to create the manifest; --verify only reads it. The
manifest and its index exclude themselves to avoid recursive identities.
"""
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
EXCLUDED = {'manifest.sha256', 'manifest_index.json'}


def sha(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            result.update(chunk)
    return result.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    paths = sorted(path for path in ROOT.rglob('*')
                   if path.is_file() and str(path.relative_to(ROOT)) not in EXCLUDED)
    if not args.verify:
        with (ROOT/'manifest.sha256').open('w') as stream:
            for path in paths:
                stream.write(sha(path)+'  '+str(path.relative_to(ROOT))+'\n')
        (ROOT/'manifest_index.json').write_text(json.dumps(dict(
            files=len(paths), bytes=sum(path.stat().st_size for path in paths),
            excluded=sorted(EXCLUDED), manifest_sha256=sha(ROOT/'manifest.sha256'),
            source='current follow-up tree; external raw inputs bound by sibling engineering manifest',
            repository_policy='reports, scripts, results and native CDRs committed; copied system binaries and Python bytecode retained locally only'), indent=2)+'\n')
    expected = {}
    for line in (ROOT/'manifest.sha256').read_text().splitlines():
        identity, name = line.split('  ', 1)
        if name in expected:
            raise ValueError('DUPLICATE_MANIFEST_PATH:'+name)
        expected[name] = identity
    actual_names = {str(path.relative_to(ROOT)) for path in paths}
    if set(expected) != actual_names:
        raise ValueError('EVIDENCE_FILE_SET_CHANGED')
    for path in paths:
        if sha(path) != expected[str(path.relative_to(ROOT))]:
            raise ValueError('EVIDENCE_BYTES_CHANGED:'+str(path))
    index = json.loads((ROOT/'manifest_index.json').read_text())
    assert index['files'] == len(expected)
    assert index['manifest_sha256'] == sha(ROOT/'manifest.sha256')
    print(json.dumps(dict(status='pass', files=len(paths), bytes=index['bytes'])))


if __name__ == '__main__':
    main()
