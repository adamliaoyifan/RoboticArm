"""Verify durable replay bytes before the owned native processes are stopped."""
from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path
import time

from connection_replay_inputs import boundary_bytes


def verify_capture(folder, inventory):
    began = time.monotonic()
    errors, counts = [], Counter()
    verified = 0
    def verify(name, raw, stored, expected):
        nonlocal verified
        if hashlib.sha256(raw).hexdigest() != expected['sha256']:
            errors.append('RAW_SHA:' + name)
        if hashlib.sha256(stored).hexdigest() != expected['stored_sha256']:
            errors.append('STORED_SHA:' + name)
        verified += 1
    for name, metadata in inventory.items():
        try:
            relative = Path(name)
            if relative.is_absolute() or '..' in relative.parts:
                raise ValueError('INVALID_INVENTORY_PATH')
            stored = (folder/relative).read_bytes()
            verify(name, gzip.decompress(stored), stored, metadata)
        except Exception as error:
            errors.append('PAYLOAD:' + name + ':' + type(error).__name__)
    journal = folder/'prepare/boundaries.jsonl'
    if journal.is_file():
        try:
            lines = journal.read_text().splitlines()
        except Exception as error:
            errors.append('JOURNAL:' + type(error).__name__)
            lines = []
        for line in lines:
            try:
                row = json.loads(line)
                raw = boundary_bytes(folder/'prepare', row)
                verify(row['file'], raw, (folder/'prepare'/row['file']).read_bytes(), row)
                counts[row['boundary']] += 1
            except Exception as error:
                errors.append('BOUNDARY:' + type(error).__name__)
    for name, count in counts.items():
        if name.endswith('_request') and count != counts[name[:-8]+'_response']:
            errors.append('UNPAIRED_RPC:' + name)
    complete = not errors and all(n in inventory for n in
        ('prepare_request.cdr.gz', 'prepare_response.cdr.gz'))
    return dict(replay_possible=complete, raw_sha_errors=errors, payloads_verified=verified,
                verification_wall_s=time.monotonic()-began, verified_before_native_teardown=True)
