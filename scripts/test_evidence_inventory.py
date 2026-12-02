"""Bounded filesystem controls for allocated evidence accounting."""
import gzip
import hashlib
import json
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent))
from evidence_inventory import inventory


def test_inventory_does_not_follow_directory_links(tmp_path):
    root = tmp_path / 'root'
    root.mkdir()
    outside = tmp_path / 'outside'
    outside.mkdir()
    (outside / 'not_evidence').write_text('outside')
    (root / 'link').symlink_to(outside, target_is_directory=True)
    (root / 'input').write_bytes(b'input bytes')
    output = tmp_path / 'inventory.gz'
    summary = tmp_path / 'summary.json'
    inventory(root, output, summary, ['input'])
    with gzip.open(output, 'rt') as stream:
        rows = {row['path']: row for row in map(json.loads, stream)}
    assert set(rows) == {'input', 'link'}
    assert rows['link']['kind'] == 'symlink'
    assert rows['input']['sha256'] == hashlib.sha256(b'input bytes').hexdigest()


def test_hardlinks_count_all_paths_but_blocks_once(tmp_path):
    root = tmp_path / 'root'
    root.mkdir()
    (root / 'a').write_bytes(b'bytes' * 1000)
    os.link(root / 'a', root / 'b')
    summary = tmp_path / 'summary.json'
    inventory(root, tmp_path / 'inventory.gz', summary, [])
    result = json.loads(summary.read_text())
    assert result['counts']['file'] == 2
    assert result['allocated_unique_bytes'] == (root / 'a').stat().st_blocks * 512
