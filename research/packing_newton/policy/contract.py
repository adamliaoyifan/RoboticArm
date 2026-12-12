"""Data-only handoff between the Humble and installed research processes."""
import hashlib
import json
from pathlib import Path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def specification():
    return json.loads(Path(__file__).with_name('n2.json').read_bytes())


def read_manifest(path):
    data = json.loads(path.read_bytes())
    if data['spec'] != specification():
        raise ValueError('N2_SPEC_MISMATCH')
    for name in ('geometry.npz', 'expected.npy', 'decisions.json.gz', 'tune.npz', 'tune_expected.npy'):
        if digest(path.parent / name) != data['sha256'][name]:
            raise ValueError('N2_INPUT_MISMATCH:' + name)
    return data['spec']
