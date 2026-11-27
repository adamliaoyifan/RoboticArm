#!/usr/bin/env python3
"""Delete explicitly classified evidence files, preserving an auditable ledger.

Classification is a human decision, never inferred from age/size/extensions.
This tool only enforces the approved file list, retained dependency identities,
quiescence, containment and resumable deletion. See evidence_retention.md.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import stat
import time


class Refusal(RuntimeError):
    pass


def relative_parts(value: str) -> tuple[str, ...]:
    path = PurePosixPath(value)
    if not value or not path.parts or path.is_absolute() or '..' in path.parts or str(path) != value:
        raise Refusal(f'noncanonical relative path: {value}')
    return path.parts


@contextmanager
def parent_fd(root: Path, value: str):
    """Walk directory descriptors with O_NOFOLLOW, never a resolved symlink."""
    parts = relative_parts(value)
    fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        for part in parts[:-1]:
            child = os.open(part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW,
                            dir_fd=fd)
            os.close(fd)
            fd = child
        yield fd, parts[-1]
    finally:
        os.close(fd)


def identity(st: os.stat_result) -> dict:
    return {key: getattr(st, 'st_' + key) for key in
            ('dev', 'ino', 'mode', 'size', 'mtime_ns', 'ctime_ns', 'nlink')}


def snapshot(root: Path, path: str) -> dict:
    with parent_fd(root, path) as (directory, name):
        fd = os.open(name, os.O_RDONLY | os.O_NOFOLLOW, dir_fd=directory)
        try:
            before = os.fstat(fd)
            if not stat.S_ISREG(before.st_mode):
                raise Refusal(f'not a regular file: {path}')
            digest = hashlib.sha256()
            while data := os.read(fd, 1024 * 1024):
                digest.update(data)
            if identity(before) != identity(os.fstat(fd)):
                raise Refusal(f'changed while hashing: {path}')
            return dict(path=path, identity=identity(before),
                        allocated_bytes=before.st_blocks * 512,
                        sha256=digest.hexdigest())
        finally:
            os.close(fd)


def check_snapshot(root: Path, expected: dict) -> None:
    actual = snapshot(root, expected['path'])
    if actual != {key: expected[key] for key in actual}:
        raise Refusal(f'identity/content changed: {expected["path"]}')


def process_identity(process: Path) -> dict:
    status = (process / 'stat').read_text()
    # comm can contain spaces/parentheses; fields after its final ')' start at state.
    rest = status[status.rfind(')') + 2:].split()
    return dict(pid=int(process.name), start_ticks=int(rest[19]),
                comm=(process / 'comm').read_text().strip(), state=rest[0])


def assert_unused(root: Path, paths: list[str]) -> list[dict]:
    """Reject open descriptors and memory mappings under candidate paths.

    Only same-user processes are inspectable without privilege. Report inaccessible
    processes as a visibility limitation, not a global deletion veto.
    Zombies own no open files. Processes exiting during inspection are harmless.
"""
    targets = {str(root / path) for path in paths}
    inaccessible = []
    for process in Path('/proc').iterdir():
        if not process.name.isdigit() or int(process.name) == os.getpid():
            continue
        try:
            if process.stat().st_uid != os.getuid():
                continue
            process_state = process_identity(process)
            if process_state['state'] == 'Z':
                continue
            for fd in (process / 'fd').iterdir():
                try:
                    target = os.readlink(fd).removesuffix(' (deleted)')
                except FileNotFoundError:
                    continue
                if target in targets:
                    raise Refusal(f'in use by pid {process.name}: {target}')
            for line in (process / 'maps').read_text().splitlines():
                fields = line.split(maxsplit=5)
                if len(fields) == 6 and fields[5].removesuffix(' (deleted)') in targets:
                    raise Refusal(f'mapped by pid {process.name}: {fields[5]}')
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError as error:
            inaccessible.append(dict(pid=int(process.name), reason=str(error)))
    return inaccessible


def root_identity(root: Path) -> dict:
    st = root.lstat()
    if not stat.S_ISDIR(st.st_mode) or root != root.resolve():
        raise Refusal('root must be an absolute directory without symlink ancestors')
    return dict(path=str(root), dev=st.st_dev, ino=st.st_ino)


def create_plan(root: Path, classification: dict) -> dict:
    root_state = root_identity(root)
    protected = classification['protected_prefixes']
    for prefix in protected:
        relative_parts(prefix)
    entries = classification['delete']
    paths = [entry['path'] for entry in entries]
    if len(set(paths)) != len(paths):
        raise Refusal('duplicate deletion path')
    for entry in entries:
        relative_parts(entry['path'])
        if not entry.get('reason') or not entry.get('category') or not entry.get('proofs'):
            raise Refusal('each deletion needs category, reason and retained proof files')
        if any(entry['path'] == p or entry['path'].startswith(p + '/') for p in protected):
            raise Refusal(f'protected path: {entry["path"]}')
    proof_paths = sorted({p for entry in entries for p in entry['proofs']})
    if set(proof_paths) & set(paths):
        raise Refusal('retained proof also scheduled for deletion')
    inaccessible = assert_unused(root, paths)
    return dict(schema=1, created_ns=time.time_ns(), root=root_state,
                protected_prefixes=protected,
                inaccessible_processes=inaccessible,
                delete=[dict(**snapshot(root, entry['path']),
                             category=entry['category'], reason=entry['reason'],
                             proofs=entry['proofs']) for entry in entries],
                retained=[snapshot(root, path) for path in proof_paths])


def ledger_states(ledger: Path) -> dict:
    states = {}
    if ledger.exists():
        for line in ledger.read_text().splitlines():
            row = json.loads(line)
            states[row['path']] = row
    return states


def append_ledger(stream, row: dict) -> None:
    stream.write(json.dumps(dict(time_ns=time.time_ns(), **row), sort_keys=True) + '\n')
    stream.flush()
    os.fsync(stream.fileno())


def execute(plan: dict, ledger: Path, *, apply: bool = False) -> dict:
    root = Path(plan['root']['path'])
    if root_identity(root) != plan['root']:
        raise Refusal('evidence root identity changed')
    # Bind every ledger record to the exact immutable plan, including resumption.
    plan_hash = hashlib.sha256(json.dumps(plan, sort_keys=True).encode()).hexdigest()
    states = ledger_states(ledger)
    if any(row['plan_sha256'] != plan_hash for row in states.values()):
        raise Refusal('ledger belongs to a different plan')
    for entry in plan['retained']:
        check_snapshot(root, entry)
    pending = []
    recovered = []
    for entry in plan['delete']:
        path = entry['path']
        if any(path == p or path.startswith(p + '/') for p in plan['protected_prefixes']):
            raise Refusal(f'protected path: {path}')
        try:
            check_snapshot(root, entry)
        except FileNotFoundError:
            if path not in states:
                raise Refusal(f'missing without deletion ledger: {path}')
            if states[path]['state'] == 'intent':
                recovered.append(entry)
            continue
        if path in states and states[path]['state'] == 'deleted':
            raise Refusal(f'deleted path reappeared: {path}')
        pending.append(entry)
    inaccessible = assert_unused(root, [entry['path'] for entry in pending])
    result = dict(apply=apply, planned_files=len(plan['delete']),
                  pending_files=len(pending), already_absent=len(plan['delete']) - len(pending),
                  deleted_files=0, released_file_allocation_bytes=0,
                  retained_proofs_verified=len(plan['retained']),
                  inaccessible_processes=inaccessible)
    if not apply:
        return result
    available_before = os.statvfs(root).f_bavail * os.statvfs(root).f_frsize
    with ledger.open('a') as stream:
        for entry in recovered:
            append_ledger(stream, dict(path=entry['path'], state='deleted',
                          plan_sha256=plan_hash, recovery='absent after durable intent',
                          released_file_allocation_bytes=None))
        for entry in pending:
            # Full-plan preflight above prevents partial changes on known errors.
            # Recheck immediately before unlink, which is confined by directory fd.
            check_snapshot(root, entry)
            with parent_fd(root, entry['path']) as (directory, name):
                st = os.stat(name, dir_fd=directory, follow_symlinks=False)
                if identity(st) != entry['identity']:
                    raise Refusal(f'changed before unlink: {entry["path"]}')
                freed = st.st_blocks * 512 if st.st_nlink == 1 else 0
                append_ledger(stream, dict(path=entry['path'], state='intent',
                              plan_sha256=plan_hash, sha256=entry['sha256'],
                              identity=entry['identity'], category=entry['category'],
                              reason=entry['reason'], proofs=entry['proofs']))
                os.unlink(name, dir_fd=directory)
                os.fsync(directory)
                append_ledger(stream, dict(path=entry['path'], state='deleted',
                              plan_sha256=plan_hash,
                              released_file_allocation_bytes=freed))
            result['deleted_files'] += 1
            result['released_file_allocation_bytes'] += freed
    for entry in plan['retained']:
        check_snapshot(root, entry)
    result['filesystem_available_delta_bytes'] = (
        os.statvfs(root).f_bavail * os.statvfs(root).f_frsize - available_before)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    prepare = sub.add_parser('plan')
    prepare.add_argument('--root', type=Path, required=True)
    prepare.add_argument('--classification', type=Path, required=True)
    prepare.add_argument('--out', type=Path, required=True)
    for name in ('dry-run', 'apply', 'verify'):
        command = sub.add_parser(name)
        command.add_argument('--plan', type=Path, required=True)
        command.add_argument('--ledger', type=Path, required=True)
        command.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if args.command == 'plan':
        result = create_plan(args.root.absolute(), json.loads(args.classification.read_text()))
    else:
        result = execute(json.loads(args.plan.read_text()), args.ledger,
                         apply=args.command == 'apply')
        if args.command == 'verify' and result['pending_files']:
            raise Refusal('verification found planned files still present')
    with args.out.open('x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k not in ('delete', 'retained')}))


if __name__ == '__main__':
    main()
