"""Evidence accounting must refuse corrupt inputs and avoid double charging."""
import gzip
import hashlib
import sys
from pathlib import Path

import pytest

sys.path.insert(0,str(Path(__file__).parent))
from packing_diagnosis.evidence import interval_union, raw_record, split_requests


def test_interval_union_counts_nested_concurrent_and_disjoint_work_once():
    assert interval_union([(0,10),(2,4),(8,12),(15,16)])==13
    assert interval_union([])==0
    with pytest.raises(ValueError,match='reversed'):interval_union([(2,1)])


def test_record_rejects_changed_compressed_bytes_even_when_payload_decompresses(tmp_path):
    raw=b'exact input to candidate generation'
    stored=gzip.compress(raw,mtime=0)
    path=tmp_path/'page.gz';path.write_bytes(stored)
    row=dict(file=path.name,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest(),
             stored_sha256=hashlib.sha256(stored).hexdigest())
    assert raw_record(tmp_path,row)==raw
    path.write_bytes(gzip.compress(raw,mtime=1))
    with pytest.raises(ValueError,match='stored hash'):raw_record(tmp_path,row)


def test_request_partition_keeps_later_map_refresh_inside_its_own_case():
    rows=[dict(boundary=name) for name in ['prepare_request','observer_get_snapshot_response',
          'observer_get_snapshot_response','prepare_response','prepare_request','prepare_response']]
    groups=split_requests(rows)
    assert list(map(len,groups))==[4,2]
    assert groups[0][2]['boundary']=='observer_get_snapshot_response'
