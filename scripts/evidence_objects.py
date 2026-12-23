#!/usr/bin/python3
"""Pack closed evidence outside sealed directories and restore without overwrites."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import tempfile

from evidence_retention import Refusal, assert_unused, identity, relative_parts, snapshot


def regular_path(root, name):
    path = root.joinpath(*relative_parts(name))
    if path.resolve() != path or path.is_symlink():
        raise Refusal(f'noncanonical path: {path}')
    return path


def digest(path):
    with path.open('rb') as stream:
        h = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024**2), b''):
            h.update(chunk)
        return h.hexdigest()


def publish(source, target):
    os.link(source, target)
    fd = os.open(target.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def pack(root, name, store):
    """The caller checks closure and groups open-file checks for large batches."""
    path = regular_path(root, name)
    before = snapshot(root, name)
    sha = before['sha256']
    store.mkdir(parents=True, exist_ok=True)
    blob = regular_path(store, sha + '.zst')
    if not blob.exists():
        with tempfile.NamedTemporaryFile(dir=store) as out:
            subprocess.run(['zstd', '-q', '-3', '-T2', '-c', '--', path], stdout=out, check=True)
            os.fsync(out.fileno())
            try:
                publish(out.name, blob)
            except FileExistsError:
                pass
    if not stat.S_ISREG(blob.lstat().st_mode) or identity(path.stat()) != before['identity']:
        raise Refusal(f'file changed: {name}')
    return dict(source=before, compressed_sha256=digest(blob), compressed_bytes=blob.stat().st_size)


def restore(record, store, target, reserve=0):
    """Publish a new inode after checking both hashes and the restored length."""
    source = record['source']
    info = source['identity']
    blob = regular_path(store, source['sha256'] + '.zst')
    if not stat.S_ISREG(blob.lstat().st_mode) or digest(blob) != record['compressed_sha256']:
        raise Refusal('compressed object mismatch')
    if target.exists() or target.is_symlink():
        raise Refusal(f'restore destination exists: {target}')
    if reserve < 0 or shutil.disk_usage(target.parent).free < info['size'] + reserve:
        raise Refusal('insufficient restore space')
    with tempfile.NamedTemporaryFile(dir=target.parent) as out:
        subprocess.run(['zstd', '-q', '-d', '-c', '--', blob], stdout=out, check=True)
        if os.fstat(out.fileno()).st_size != info['size'] or digest(Path(out.name)) != source['sha256']:
            raise Refusal('restored object mismatch')
        os.fchmod(out.fileno(), info['mode'] & 0o777)
        os.utime(out.fileno(), ns=(info['mtime_ns'], info['mtime_ns']))
        os.fsync(out.fileno())
        publish(out.name, target)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['pack', 'restore'])
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--store', required=True, type=Path)
    parser.add_argument('--ledger', required=True, type=Path)
    parser.add_argument('--reserve-bytes', type=int, default=0)
    parser.add_argument('--prefix', help='restore all ledger entries under this relative directory')
    parser.add_argument('files', nargs='*', help='explicit paths relative to root')
    args = parser.parse_intermixed_args(argv)
    if args.prefix is not None:
        if args.action != 'restore' or args.files:
            parser.error('--prefix replaces the file list for restore only')
        relative_parts(args.prefix)
    elif not args.files or len(args.files) != len(set(args.files)):
        parser.error('supply unique source paths')
    root, store = args.root.resolve(), args.store.resolve()
    if args.action == 'pack':
        assert_unused(root, args.files)
        with args.ledger.open('x') as ledger:
            for name in args.files:
                row = pack(root, name, store)
                with tempfile.TemporaryDirectory(dir=store) as tmp:
                    restore(row, store, Path(tmp) / 'check', args.reserve_bytes)
                print(json.dumps(row), file=ledger, flush=True)
                os.fsync(ledger.fileno())
    else:
        with args.ledger.open() as ledger:
            records = [json.loads(line) for line in ledger]
        index = {r['source']['path']: r for r in records}
        names = args.files if args.prefix is None else [
            name for name in index if name.startswith(args.prefix + '/')]
        if not names or len(index) != len(records) or set(names) - index.keys():
            raise Refusal('ambiguous or missing source path')
        targets = {name: regular_path(root, name) for name in names}
        for target in targets.values():
            if target.exists():
                raise Refusal(f'restore destination exists: {target}')
        for name, target in targets.items():
            target.parent.mkdir(parents=True, exist_ok=True)
            restore(index[name], store, target, args.reserve_bytes)


if __name__ == '__main__':
    main()
