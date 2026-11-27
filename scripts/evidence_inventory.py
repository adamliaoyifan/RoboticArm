#!/usr/bin/env python3
"""Inventory evidence without following directory symlinks or printing its tree."""
import argparse
from collections import Counter
import gzip
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import tempfile


def inventory(root: Path, output: Path, summary_path: Path, hash_prefixes: list[str]):
    if output.exists() or summary_path.exists():
        raise ValueError('inventory output already exists')
    counts = Counter()
    topics = Counter()
    inodes = set()
    hashed = 0
    allocated = 0
    # The temporary stream lives outside the tree being measured.
    with tempfile.TemporaryFile() as temporary:
        with gzip.open(temporary, 'wt') as stream:
            for directory, directories, files in os.walk(root, followlinks=False):
                for name in sorted(directories + files):
                    path = Path(directory) / name
                    st = path.lstat()
                    relative = str(path.relative_to(root))
                    kind = ('file' if stat.S_ISREG(st.st_mode) else
                            'directory' if stat.S_ISDIR(st.st_mode) else
                            'symlink' if stat.S_ISLNK(st.st_mode) else 'other')
                    row = dict(path=relative, kind=kind, dev=st.st_dev, ino=st.st_ino,
                               size=st.st_size, allocated=st.st_blocks * 512,
                               nlink=st.st_nlink, mode=st.st_mode,
                               mtime_ns=st.st_mtime_ns, ctime_ns=st.st_ctime_ns)
                    if kind == 'symlink':
                        row['target'] = os.readlink(path)
                    if kind == 'file' and any(relative == prefix or relative.startswith(prefix + '/')
                                              for prefix in hash_prefixes):
                        digest = hashlib.sha256()
                        with path.open('rb') as source:
                            while data := source.read(1024 * 1024):
                                digest.update(data)
                        after = path.stat()
                        if (st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns) != (
                                after.st_ino, after.st_size, after.st_mtime_ns, after.st_ctime_ns):
                            raise ValueError(f'protected file changed while hashing: {relative}')
                        row['sha256'] = digest.hexdigest()
                        hashed += 1
                    stream.write(json.dumps(row, separators=(',', ':')) + '\n')
                    counts[kind] += 1
                    if (st.st_dev, st.st_ino) not in inodes:
                        inodes.add((st.st_dev, st.st_ino))
                        allocated += row['allocated']
                        topics[relative.split('/')[0]] += row['allocated']
        temporary.seek(0)
        with output.open('xb') as destination:
            shutil.copyfileobj(temporary, destination)
    summary = dict(root=str(root), entries=sum(counts.values()), counts=counts,
                   allocated_unique_bytes=allocated, protected_files_hashed=hashed,
                   hash_prefixes=hash_prefixes, topics=dict(topics.most_common()))
    with summary_path.open('x') as stream:
        json.dump(summary, stream, indent=2)
        stream.write('\n')
    print(json.dumps({k: v for k, v in summary.items() if k != 'topics'}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--summary', type=Path, required=True)
    parser.add_argument('--hash-prefix', action='append', default=[])
    args = parser.parse_args()
    inventory(args.root.resolve(), args.out, args.summary, args.hash_prefix)


if __name__ == '__main__':
    main()
