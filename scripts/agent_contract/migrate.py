#!/usr/bin/env python3
"""Preview/apply a reviewed document migration, refusing drift and collisions.

The plan carries exact before/after bytes. This is not an inference engine: a
human/agent must review field provenance before --apply. A second invocation
accepts matching after-bytes and can resume remaining unchanged before-bytes.
"""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import tempfile


def digest(data):
    return hashlib.sha256(data).hexdigest()


def safe_path(root, relative):
    path = Path(relative)
    if path.is_absolute() or '..' in path.parts or path.suffix != '.md':
        raise ValueError(f'unsafe document path: {relative}')
    target = root / path
    if not target.resolve().is_relative_to(root.resolve()) or target.is_symlink():
        raise ValueError(f'unsafe document target: {relative}')
    return target


def migrate(root, plan, apply=False):
    if plan.get('schema') != 'agent-document-migration-v1':
        raise ValueError('invalid migration schema')
    entries = plan['entries']
    sources, targets = set(), set()
    pending = []
    # Validate the entire transaction before touching any document.
    for entry in entries:
        old, new = entry['old_path'], entry['new_path']
        if old in sources or new in targets:
            raise ValueError('duplicate migration source or target')
        sources.add(old)
        targets.add(new)
        source, target = safe_path(root, old), safe_path(root, new)
        after = entry['after_text'].encode('utf-8')
        if source == target and source.is_file() and source.read_bytes() == after:
            continue
        if source != target and not source.exists() and target.is_file() and target.read_bytes() == after:
            continue
        if not source.is_file() or digest(source.read_bytes()) != entry['before_sha256']:
            raise ValueError(f'input drift: {old}')
        if source != target and target.exists():
            raise ValueError(f'target collision: {new}')
        pending.append((source, target, after))
    if any(old != new and new in sources for old, new in ((e['old_path'], e['new_path']) for e in entries)):
        raise ValueError('migration rename overlaps a source')
    if apply:
        for source, target, after in pending:
            # Cooperating mailbox writers use this same lock (held by main).
            # Recheck immediately before replacing; never silently overwrite.
            entry = next(e for e in entries if root / e['old_path'] == source)
            if digest(source.read_bytes()) != entry['before_sha256'] or (source != target and target.exists()):
                raise ValueError(f'concurrent input drift: {source}')
            mode = source.stat().st_mode & 0o777
            fd, temporary = tempfile.mkstemp(prefix='.agent-migration-', dir=target.parent)
            try:
                with os.fdopen(fd, 'wb') as handle:
                    handle.write(after)
                    handle.flush()
                    os.fsync(handle.fileno())
                os.chmod(temporary, mode)
                if source == target:
                    os.replace(temporary, target)
                else:
                    # Hard-link creation is atomic and refuses an existing target.
                    os.link(temporary, target)
                    os.unlink(temporary)
                    source.unlink()
            finally:
                if os.path.exists(temporary):
                    os.unlink(temporary)
    return {'verdict': 'PASS', 'mode': 'apply' if apply else 'preview', 'changes': len(pending)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True)
    parser.add_argument('--root', type=Path, default=Path.cwd())
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    try:
        with open('/tmp/elfin_humble_agents_open.lock', 'a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            result = migrate(args.root.resolve(), json.loads(args.plan.read_text()), args.apply)
    except (ValueError, OSError, KeyError, TypeError) as error:
        print(json.dumps({'verdict': 'FAIL', 'reason': str(error)}))
        return 1
    print(json.dumps(result))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
