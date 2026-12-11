"""Replay capture qualification uses actual compressed bytes and boundary pairs."""
import gzip
import hashlib
import json

import pytest
from planning_capture_integrity import verify_capture


def fixture(folder):
    inventory = {}
    for name in ('prepare_request.cdr.gz', 'prepare_response.cdr.gz'):
        raw = name.encode()
        stored = gzip.compress(raw, mtime=0)
        (folder/name).write_bytes(stored)
        inventory[name] = dict(sha256=hashlib.sha256(raw).hexdigest(),
                              stored_sha256=hashlib.sha256(stored).hexdigest())
    return inventory


def test_healthy_durable_capture(tmp_path):
    result = verify_capture(tmp_path, fixture(tmp_path))
    assert result['replay_possible'] and not result['raw_sha_errors']
    assert result['payloads_verified'] == 2 and result['verified_before_native_teardown']


@pytest.mark.parametrize('failure', ['missing', 'corrupt', 'raw_hash', 'stored_hash', 'unpaired'])
def test_corrupt_or_incomplete_capture_cannot_pass(tmp_path, failure):
    inventory = fixture(tmp_path)
    path = tmp_path/'prepare_response.cdr.gz'
    if failure == 'missing':
        path.unlink()
    elif failure == 'corrupt':
        path.write_bytes(b'not gzip')
    elif failure.endswith('hash'):
        inventory[path.name]['sha256' if failure == 'raw_hash' else 'stored_sha256'] = 'wrong'
    else:
        folder = tmp_path/'prepare'
        folder.mkdir()
        stored = path.read_bytes()
        (folder/'request.cdr.gz').write_bytes(stored)
        row = dict(boundary='certification_request', file='request.cdr.gz', encoding='gzip',
                   **inventory[path.name])
        (folder/'boundaries.jsonl').write_text(json.dumps(row)+'\n')
    result = verify_capture(tmp_path, inventory)
    assert not result['replay_possible'] and result['raw_sha_errors']
    if failure == 'unpaired':
        assert result['raw_sha_errors'] == ['UNPAIRED_RPC:certification_request']
