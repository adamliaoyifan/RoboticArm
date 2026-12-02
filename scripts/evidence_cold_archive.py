#!/usr/bin/env python3
"""Make verified standard zstd cold copies; never delete the source.

Only an explicit list of closed evidence with no direct active/test consumer is
eligible. Review the archive ledger before passing it to evidence_retention.
Restore with: zstd -d -o ORIGINAL ORIGINAL.zst
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

from evidence_retention import Refusal, assert_unused, identity, snapshot


def decompressed_sha256(archive: Path) -> str:
    process = subprocess.Popen(['zstd', '-q', '-d', '-c', str(archive)], stdout=subprocess.PIPE)
    digest = hashlib.sha256()
    try:
        while data := process.stdout.read(1024 * 1024):
            digest.update(data)
    finally:
        process.stdout.close()
        code = process.wait()
    if code:
        raise Refusal(f'zstd verification failed: {archive}')
    return digest.hexdigest()


def archive_file(root: Path, relative: str) -> dict:
    source = root / relative
    archived = source.with_name(source.name + '.zst')
    if archived.exists() or archived.is_symlink():
        raise Refusal(f'archive already exists: {archived}')
    visibility = assert_unused(root, [relative])
    before = snapshot(root, relative)
    subprocess.run(['zstd', '-q', '-T2', '-3', '--no-progress', str(source),
                    '-o', str(archived)], check=True)
    restored = decompressed_sha256(archived)
    if restored != before['sha256'] or identity(source.stat()) != before['identity']:
        raise Refusal(f'source identity/round trip changed: {source}')
    archived_snapshot = snapshot(root, str(archived.relative_to(root)))
    with archived.open('rb') as stream:
        os.fsync(stream.fileno())
    return dict(source=before, compressed=archived_snapshot, restored_sha256=restored,
                restored_bytes=before['identity']['size'],
                net_file_allocation_reclaimable_bytes=(before['allocated_bytes'] -
                                                       archived_snapshot['allocated_bytes']),
                restore_argv=['zstd', '-d', '-o', str(source), str(archived)],
                inaccessible_processes=visibility)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--files', type=Path, required=True,
                        help='JSON list of explicitly classified relative filenames')
    parser.add_argument('--ledger', type=Path, required=True)
    args = parser.parse_args()
    with args.ledger.open('x') as output:
        for relative in json.loads(args.files.read_text()):
            result = archive_file(args.root.resolve(), relative)
            output.write(json.dumps(result, sort_keys=True) + '\n')
            output.flush()
            os.fsync(output.fileno())
            print(json.dumps(dict(path=relative,
                source_bytes=result['source']['allocated_bytes'],
                compressed_bytes=result['compressed']['allocated_bytes'])), flush=True)


if __name__ == '__main__':
    main()
