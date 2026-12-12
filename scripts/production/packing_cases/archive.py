"""Content-bound references into one original recording, never copies of its payload."""
import hashlib
import json
from pathlib import Path


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def one(items, label):
    values = list(items)
    if len(values) != 1:
        raise ValueError(f'EXPECTED_ONE_{label}:{len(values)}')
    return values[0]


class Inputs:
    def __init__(self, root):
        self.root = Path(root).resolve(strict=True)
        if not self.root.is_dir():
            raise ValueError('RUN_DIRECTORY_REQUIRED')
        self.files = {}

    def read(self, path, expected=None):
        path = (self.root / path).resolve(strict=True)
        name = str(path.relative_to(self.root))
        raw = path.read_bytes()
        digest = sha(raw)
        if expected is not None and digest != expected:
            raise ValueError('ARCHIVE_DIGEST_MISMATCH:' + name)
        if self.files.setdefault(name, digest) != digest:
            raise ValueError('ARCHIVE_CHANGED:' + name)
        return raw

    def json(self, path):
        return json.loads(self.read(path))

    def lines(self, path):
        return [json.loads(line) for line in self.read(path).splitlines()]


def write_result(folder, name, report):
    raw = json.dumps(report, sort_keys=True, indent=2, allow_nan=False).encode() + b'\n'
    folder.mkdir(parents=True, exist_ok=False)
    (folder / (name + '.json')).write_bytes(raw)
    (folder / (name + '.sha256')).write_text(sha(raw) + '\n')


def inspect_case(folder):
    raw = (folder / 'case.json').read_bytes()
    if sha(raw) != (folder / 'case.sha256').read_text().strip():
        raise ValueError('CASE_DIGEST_MISMATCH')
    case = json.loads(raw)
    if case['schema'] != 'packing-failure-v1' or not case['files']:
        raise ValueError('CASE_SCHEMA_MISMATCH')
    inputs = Inputs(case['source'])
    for name, checksum in case['files'].items():
        inputs.read(name, checksum)
    return case
