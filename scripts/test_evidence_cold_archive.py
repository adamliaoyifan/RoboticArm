"""Real zstd round-trip controls for cold evidence preservation."""
import hashlib
from pathlib import Path
import sqlite3
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from evidence_cold_archive import archive_file, decompressed_sha256
from evidence_retention import Refusal


def test_sqlite_round_trip_keeps_exact_bytes_and_reads(tmp_path):
    db = tmp_path / 'record.db3'
    with sqlite3.connect(db) as connection:
        connection.execute('create table messages(timestamp integer, data blob)')
        connection.execute('insert into messages values (?, ?)', (123456789, bytes(range(256)) * 100))
    original = db.read_bytes()
    result = archive_file(tmp_path, 'record.db3')
    assert db.read_bytes() == original
    assert result['restored_sha256'] == hashlib.sha256(original).hexdigest()
    restored = tmp_path / 'restored.db3'
    subprocess.run(['zstd', '-q', '-d', '-o', str(restored), str(db) + '.zst'], check=True)
    assert restored.read_bytes() == original
    with sqlite3.connect(f'file:{restored}?mode=ro', uri=True) as connection:
        assert connection.execute('select timestamp, length(data) from messages').fetchall() == [(123456789, 25600)]


def test_existing_archive_refuses_without_overwrite(tmp_path):
    (tmp_path / 'data').write_bytes(b'original')
    (tmp_path / 'data.zst').write_bytes(b'existing')
    with pytest.raises(Refusal, match='already exists'):
        archive_file(tmp_path, 'data')
    assert (tmp_path / 'data.zst').read_bytes() == b'existing'


def test_corrupt_compression_refuses(tmp_path):
    target = tmp_path / 'broken.zst'
    target.write_bytes(b'not a zstd stream')
    with pytest.raises(Refusal, match='verification failed'):
        decompressed_sha256(target)
