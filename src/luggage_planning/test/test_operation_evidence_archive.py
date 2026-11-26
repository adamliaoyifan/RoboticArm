"""Replay-critical CDR remains exact within a stored-byte evidence budget."""
import gzip
import hashlib
import json
import threading
from types import SimpleNamespace

import pytest
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.joint_operation.preparation_profile import (
    PreparationBudget, PREPARATION_TERMINAL_EVIDENCE_BYTES,
)


def test_repeated_private_scene_capture_is_lossless_and_accounts_stored_bytes(tmp_path):
    owner = SimpleNamespace(budget=PreparationBudget(), _evidence=str(tmp_path), _evidence_seq=0, _evidence_bytes=0, _request_evidence_bytes=0)
    raw = b"repeated-scene-mesh" * 50000
    JointOperationPrepareNode._record_owned(owner, "aperture_ik_request", raw)
    row = json.loads((tmp_path / "boundaries.jsonl").read_text())
    stored = (tmp_path / row["file"]).read_bytes()
    assert row["encoding"] == "gzip"
    assert gzip.decompress(stored) == raw
    assert row["sha256"] == hashlib.sha256(raw).hexdigest()
    assert row["stored_sha256"] == hashlib.sha256(stored).hexdigest()
    assert row["bytes"] == len(raw)
    assert owner._evidence_bytes == row["stored_bytes"] == len(stored) < len(raw) / 10


def test_full_archive_refuses_without_partial_boundary(tmp_path):
    owner = SimpleNamespace(budget=PreparationBudget(), _evidence=str(tmp_path), _evidence_seq=0,
                            _evidence_bytes=256*1024*1024, _request_evidence_bytes=256*1024*1024)
    with pytest.raises(RuntimeError, match="OPERATION_EVIDENCE_BUDGET_EXHAUSTED"):
        JointOperationPrepareNode._record_owned(owner, "request", b"scene")
    assert not list(tmp_path.iterdir())
    assert owner._evidence_seq == 0


def test_later_request_preserves_prior_archive_without_inheriting_its_budget(tmp_path):
    owner=SimpleNamespace(budget=PreparationBudget(), _evidence=str(tmp_path),_evidence_lock=threading.Lock(),
        _evidence_seq=0,_evidence_bytes=0,_request_evidence_bytes=0)
    JointOperationPrepareNode._record_owned(owner,'prepare_request',b'first')
    first=(tmp_path/'00001.cdr.gz').read_bytes()
    owner._request_evidence_bytes=256*1024*1024
    JointOperationPrepareNode._begin_request_evidence(owner)
    JointOperationPrepareNode._record_owned(owner,'prepare_request',b'second')
    assert (tmp_path/'00001.cdr.gz').read_bytes()==first
    rows=[json.loads(line) for line in (tmp_path/'boundaries.jsonl').read_text().splitlines()]
    assert len(rows)==2 and rows[0]['file']!=rows[1]['file']
    assert gzip.decompress((tmp_path/rows[1]['file']).read_bytes())==b'second'
    assert owner._evidence_bytes==sum(row['stored_bytes'] for row in rows)


@pytest.mark.parametrize("seconds, expected_mib", [(30, 256), (300, 256), (600, 512), (1200, 1024)])
def test_archive_allowance_tracks_owner_budget(seconds, expected_mib):
    assert PreparationBudget(seconds).evidence_byte_limit == expected_mib * 1024 * 1024


def test_extended_search_retains_boundaries_beyond_normal_limit(tmp_path):
    owner = SimpleNamespace(budget=PreparationBudget(1200), _evidence=str(tmp_path),
        _evidence_seq=0, _evidence_bytes=256*1024*1024,
        _request_evidence_bytes=256*1024*1024)
    raw = b"later exploration boundary"
    JointOperationPrepareNode._record_owned(owner, "aperture_ik_request", raw)
    assert gzip.decompress((tmp_path/'00001.cdr.gz').read_bytes()) == raw
    owner._request_evidence_bytes = owner.budget.evidence_byte_limit
    with pytest.raises(RuntimeError, match="OPERATION_EVIDENCE_BUDGET_EXHAUSTED"):
        JointOperationPrepareNode._record_owned(owner, "connection_request", raw)
    assert owner._evidence_seq == 1


def test_search_exhaustion_reserves_bounded_terminal_evidence(tmp_path):
    owner = SimpleNamespace(budget=PreparationBudget(), _evidence=str(tmp_path),
        _evidence_seq=0, _evidence_bytes=256*1024*1024,
        _request_evidence_bytes=256*1024*1024)
    with pytest.raises(RuntimeError, match="OPERATION_EVIDENCE_BUDGET_EXHAUSTED"):
        JointOperationPrepareNode._record_owned(owner, "local_request", b"scene")
    JointOperationPrepareNode._record_owned(owner, "prepare_response", b"budget exhausted")
    assert gzip.decompress((tmp_path/'00001.cdr.gz').read_bytes()) == b"budget exhausted"
    owner._request_evidence_bytes = owner.budget.evidence_byte_limit + PREPARATION_TERMINAL_EVIDENCE_BYTES
    with pytest.raises(RuntimeError, match="OPERATION_EVIDENCE_BUDGET_EXHAUSTED"):
        JointOperationPrepareNode._record_owned(owner, "issuance_failure_response", b"refused")
    assert owner._evidence_seq == 1
