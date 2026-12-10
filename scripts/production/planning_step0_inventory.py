"""Fingerprint Step-0 inputs and installations without changing their contents."""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import subprocess


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def inventory(root):
    rows, cached = {}, {}
    for directory, dirs, files in os.walk(root, followlinks=False):
        for name in sorted(dirs + files):
            path = Path(directory) / name
            relative = str(path.relative_to(root))
            if path.is_symlink():
                row = {'link': os.readlink(path)}
            elif path.is_file():
                row = {}
            else:
                continue
            if path.is_file():
                real = path.resolve()
                if real not in cached:
                    cached[real] = digest(real)
                row.update(sha256=cached[real], bytes=path.stat().st_size)
            rows[relative] = row
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise ValueError('fingerprint already exists')
    rows = inventory(args.root.resolve())
    raw = json.dumps(rows, sort_keys=True, separators=(',', ':')).encode()
    output = dict(root=str(args.root.resolve()), entries=len(rows),
                  sha256=hashlib.sha256(raw).hexdigest(), inventory=rows)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(gzip.compress(json.dumps(output, sort_keys=True).encode(), mtime=0))
    print(json.dumps({key: value for key, value in output.items() if key != 'inventory'}))


if __name__ == '__main__':
    main()
