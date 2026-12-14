"""Durable per-box commits and byte-exact Zstd CDR storage."""
from __future__ import annotations
import hashlib
import json
import os
from pathlib import Path
import subprocess


def sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def drop_empty_log(path) -> None:
    """An untouched redirect is not evidence."""
    path = Path(path)
    if path.is_file() and path.stat().st_size == 0:
        path.unlink()


def drop_empty_logs(directory) -> None:
    directory = Path(directory)
    if not directory.is_dir():
        return
    for path in directory.iterdir():
        if path.is_file() and path.suffix == '.log':
            drop_empty_log(path)


class CapturedLog:
    """Child stdout/stderr target. Close removes the file when the child wrote nothing."""

    def __init__(self, path):
        self.path = Path(path)
        self._file = self.path.open('w')

    @property
    def closed(self):
        return self._file.closed

    def fileno(self):
        return self._file.fileno()

    def close(self):
        if not self._file.closed:
            self._file.flush()
            self._file.close()
        drop_empty_log(self.path)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


def sync_directory(path: Path) -> None:
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def atomic_bytes(path: Path, raw: bytes) -> None:
    """Publish one new immutable artifact, never replace an existing result."""
    temporary = path.with_name(path.name + '.pending')
    with temporary.open('xb') as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
    try:
        os.link(temporary, path)
    finally:
        temporary.unlink()
    sync_directory(path.parent)


def atomic_json(path: Path, value) -> None:
    atomic_bytes(path, (json.dumps(value, indent=2, allow_nan=False) + '\n').encode())


class EvidenceStore:
    def __init__(self, root: Path):
        self.root = Path(root).resolve()
        self.root.mkdir(parents=True, exist_ok=False)
        self.inventory = {}

    def cdr(self, name: str, raw: bytes) -> dict:
        if Path(name).name != name or not name.endswith('.cdr'):
            raise ValueError('INVALID_CDR_ARTIFACT_NAME')
        return self.blob(name, raw)

    def blob(self, name: str, raw: bytes) -> dict:
        if not name or Path(name).name != name or name in ('.', '..'):
            raise ValueError('INVALID_ARTIFACT_NAME')
        target = self.root / (name + '.zst')
        pending = target.with_name(target.name + '.pending')
        with pending.open('xb') as stream:
            process = subprocess.run(['/usr/bin/zstd', '-q', '-3', '-c'], input=raw,
                                     stdout=stream, stderr=subprocess.PIPE, check=True)
            stream.flush()
            os.fsync(stream.fileno())
        stored = pending.read_bytes()
        try:
            os.link(pending, target)
        finally:
            pending.unlink()
        sync_directory(self.root)
        record = dict(file=target.name, encoding='zstd', raw_bytes=len(raw),
                      stored_bytes=len(stored), sha256=sha256(raw), stored_sha256=sha256(stored))
        self.inventory[name] = record
        return record

    def finish(self, result: dict) -> None:
        """Manifest is the commit record; payloads have reached disk first."""
        atomic_json(self.root / 'manifest.json', dict(schema='joint-shadow-box-v1',
                    result=result, payload_inventory=self.inventory))


def read_cdr(folder: Path, row: dict) -> bytes:
    root = Path(folder).resolve()
    relative = Path(row['file'])
    if relative.is_absolute() or '..' in relative.parts:
        raise ValueError('BOUNDARY_PATH_ESCAPE')
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError('BOUNDARY_PATH_ESCAPE')
    stored = path.read_bytes()
    if sha256(stored) != row['stored_sha256']:
        raise ValueError('STORED_CDR_HASH_MISMATCH')
    if row['encoding'] != 'zstd':
        raise ValueError('UNSUPPORTED_CDR_ENCODING')
    raw = subprocess.run(['/usr/bin/zstd', '-q', '-d', '-c'], input=stored,
                         capture_output=True, check=True).stdout
    if sha256(raw) != row['sha256'] or len(raw) != row['raw_bytes']:
        raise ValueError('RAW_CDR_HASH_MISMATCH')
    return raw
