"""Offline storage and crash controls for the step-engine evidence boundary."""
from hashlib import sha256
import json
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from luggage_newton import step_trace as trace


def state(seq):
    return dict(seq=seq, sim_ns=seq * 10_000_000, epoch=2**54 + 1, received_ns=2**60 + seq,
                arrival=dict(generation=1, model_name="carryon_42_1"), truth_ready=True,
                pose=[1.2345678901234567, -0., 1e-32], bodies=[[seq] * 13, [0.] * 13],
                base_fk={"tool": [seq, 1e-12]}, reference_sha256="a" * 64, contacts=2)


def write(world, count=501):
    with trace.StepTraceWriter(world) as writer:
        for seq in range(1, count + 1):
            writer.write(state(seq))
    return world / trace.DIRECTORY


def test_lossless_round_trip_and_inventory(tmp_path):
    world = tmp_path / "world"
    world.mkdir()
    folder = write(world)
    assert trace.step_trace_present(world)
    files = trace.step_trace_files(world)
    assert len(files) == 5
    assert set(files) == {str(p.relative_to(world)) for p in folder.iterdir()}
    entries = [json.loads(line) for line in (folder / trace.INDEX).read_bytes().splitlines()]
    assert [(r["first_seq"], r["last_seq"], r["count"]) for r in entries] == [
        (1, 250, 250), (251, 500, 250), (501, 501, 1)]
    assert all(r["complete"] is True for r in entries)
    expected = [state(i) for i in range(1, 502)]
    assert list(trace.iter_steps(world)) == expected
    out = tmp_path / "restore.jsonl"
    trace.restore_steps_jsonl(world, out)
    assert out.read_text() == "".join(json.dumps(s, separators=(",", ":")) + "\n" for s in expected)
    with pytest.raises(FileExistsError):
        trace.restore_steps_jsonl(world, out)
    with pytest.raises(ValueError):
        trace.restore_steps_jsonl(world, world / trace.LEGACY)


def test_legacy_with_no_final_newline(tmp_path):
    assert not trace.step_trace_present(tmp_path)
    assert trace.step_trace_progress(tmp_path) == 0
    with pytest.raises(ValueError, match="MISSING_EVIDENCE"):
        list(trace.iter_steps(tmp_path))
    path = tmp_path / trace.LEGACY
    path.write_text(json.dumps(state(1)))
    assert list(trace.iter_steps(tmp_path)) == [state(1)]
    assert trace.step_trace_files(tmp_path) == [trace.LEGACY]
    assert trace.step_trace_progress(tmp_path) == path.stat().st_size
    with pytest.raises(FileExistsError):
        write(tmp_path)


def test_never_choose_between_traces(tmp_path):
    write(tmp_path, 1)
    (tmp_path / trace.LEGACY).touch()
    for api in (trace.step_trace_files, trace.step_trace_present, trace.step_trace_progress,
                lambda folder: list(trace.iter_steps(folder))):
        with pytest.raises(ValueError, match="AMBIGUOUS"):
            api(tmp_path)


@pytest.mark.parametrize("damage", ["missing", "truncated", "corrupt", "extra", "open", "torn",
                                    "lost_tail", "reordered", "duplicate", "incomplete", "gap",
                                    "overlap", "count", "version", "symlink"])
def test_reject_damaged_inventory_or_chunk(tmp_path, damage):
    folder = write(tmp_path)
    path = folder / "chunk_000001.jsonl.zst"
    index, receipt = folder / trace.INDEX, folder / trace.RECEIPT
    lines = index.read_bytes().splitlines(keepends=True)
    if damage == "missing":
        path.unlink()
    elif damage == "truncated":
        path.write_bytes(path.read_bytes()[:-1])
    elif damage == "corrupt":
        data = bytearray(path.read_bytes())
        data[-1] ^= 1
        path.write_bytes(data)
    elif damage == "extra":
        (folder / "pending.tmp").touch()
    elif damage == "open":
        receipt.unlink()
    elif damage == "torn":
        index.write_bytes(index.read_bytes()[:-1])
    elif damage == "lost_tail":
        index.write_bytes(b"".join(lines[:-1]))
        (folder / "chunk_000002.jsonl.zst").unlink()
    elif damage == "reordered":
        index.write_bytes(b"".join(reversed(lines)))
    elif damage == "duplicate":
        index.write_bytes(lines[0] + b"".join(lines))
    elif damage == "version":
        receipt.write_text(json.dumps(dict(json.loads(receipt.read_bytes()), schema="unknown")))
    elif damage == "symlink":
        other = path.rename(tmp_path / "external.zst")
        path.symlink_to(other)
    else:
        change = {"incomplete": dict(complete=False), "gap": dict(first_seq=252),
                  "overlap": dict(first_seq=250), "count": dict(count=249)}[damage]
        lines[1] = json.dumps(dict(json.loads(lines[1]), **change)).encode() + b"\n"
        index.write_bytes(b"".join(lines))
    with pytest.raises(ValueError, match="STEP"):
        list(trace.iter_steps(tmp_path))


@pytest.mark.parametrize("field,code", [("compressed_sha256", "STEP_COMPRESSED_DIGEST"),
                                        ("uncompressed_sha256", "STEP_UNCOMPRESSED_DIGEST"),
                                        ("uncompressed_bytes", "STEP_UNCOMPRESSED_DIGEST"),
                                        ("count", "STEP_CHUNK_COUNT"),
                                        ("duplicate", "STEP_SEQUENCE"), ("reorder", "STEP_SEQUENCE")])
def test_verify_payload_even_with_matching_index_receipt(tmp_path, field, code):
    folder = write(tmp_path, 2)
    index, receipt = folder / trace.INDEX, folder / trace.RECEIPT
    row, close = json.loads(index.read_bytes()), json.loads(receipt.read_bytes())
    if field in ("duplicate", "reorder"):
        order = (1, 1) if field == "duplicate" else (2, 1)
        raw = b"".join(json.dumps(state(i)).encode() + b"\n" for i in order)
        data = trace._cli("-1", raw)
        (folder / row["file"]).write_bytes(data)
        row.update(compressed_bytes=len(data), compressed_sha256=sha256(data).hexdigest(),
                   uncompressed_bytes=len(raw), uncompressed_sha256=sha256(raw).hexdigest())
    elif field == "count":
        row.update(count=1, last_seq=1)
        close.update(steps=1)
    else:
        row[field] = 1 if field.endswith("bytes") else "0" * 64
    index.write_text(json.dumps(row) + "\n")
    receipt.write_text(json.dumps(dict(close, index_sha256=sha256(index.read_bytes()).hexdigest())))
    with pytest.raises(ValueError, match=code):
        list(trace.iter_steps(tmp_path))


def test_progress_only_advances_on_publication_and_exception_closes_tail(tmp_path, monkeypatch):
    clock = [0.]
    monkeypatch.setattr(trace, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    with pytest.raises(RuntimeError, match="early stop"):
        with trace.StepTraceWriter(tmp_path) as writer:
            writer.write(state(1))
            assert trace.step_trace_progress(tmp_path) == 0
            clock[0] += 5
            writer.write(state(2))
            assert writer.inflight is not None
            writer.flush()
            first = trace.step_trace_progress(tmp_path)
            assert first > 0
            writer.write(state(3))
            assert trace.step_trace_progress(tmp_path) == first
            with pytest.raises(ValueError, match="INCOMPLETE"):
                list(trace.iter_steps(tmp_path))
            raise RuntimeError("early stop")
    final = trace.step_trace_progress(tmp_path)
    assert final > first
    assert list(trace.iter_steps(tmp_path)) == [state(i) for i in (1, 2, 3)]
    with (tmp_path / trace.DIRECTORY / trace.INDEX).open("ab") as stream:
        stream.write(b'{"chunk_id":')
    assert trace.step_trace_progress(tmp_path) == final


def test_publication_failure_never_certifies_a_prefix(tmp_path, monkeypatch):
    original = trace._publish

    def crash(path, data):
        original(path, data)
        raise OSError("crash after rename")

    monkeypatch.setattr(trace, "_publish", crash)
    with pytest.raises(OSError, match="after rename"):
        write(tmp_path, 250)
    assert trace.step_trace_progress(tmp_path) == 0
    with pytest.raises(ValueError, match="INCOMPLETE"):
        list(trace.iter_steps(tmp_path))


def test_writer_rejects_invalid_records(tmp_path):
    with trace.StepTraceWriter(tmp_path) as writer:
        writer.write(state(1))
        for seq in (1, 3, 2., True):
            with pytest.raises(ValueError, match="SEQUENCE"):
                writer.write(state(seq))
        with pytest.raises(ValueError):
            writer.write(dict(state(2), q=[float("nan")]))
    assert list(trace.iter_steps(tmp_path)) == [state(1)]


def test_cli_interoperability(tmp_path, monkeypatch):
    with monkeypatch.context() as patch:
        patch.setattr(trace, "zstd", None)
        write(tmp_path, 2)
        assert list(trace.iter_steps(tmp_path)) == [state(1), state(2)]
    assert list(trace.iter_steps(tmp_path)) == [state(1), state(2)]


def test_bridge_preserves_collision_step_before_raising(tmp_path, monkeypatch):
    from luggage_newton import bridge
    monkeypatch.setattr(bridge.rclpy, "ok", lambda: True)
    monkeypatch.setattr(bridge.rclpy, "spin_once", lambda *a, **kw: None)
    session = SimpleNamespace(identity={"dt_ns": 10_000_000}, seq=0, advance=lambda *_: state(1))
    scene = Mock()
    scene.inspect.return_value = {"gap_m": -1.}
    worker, node = Mock(), Mock()
    worker.poll.return_value = None
    node.count_publishers.return_value = 1
    with pytest.raises(ValueError, match="motion collision"):
        bridge.stream(node, Mock(), worker, tmp_path, session, 1, None, scene)
    assert list(trace.iter_steps(tmp_path)) == [json.loads((tmp_path / "collision.json").read_bytes())]
    node.create_publisher.return_value.publish.assert_not_called()


def test_unindexed_chunk_cannot_advance_watchdog(tmp_path, monkeypatch):
    renamed, resume = Event(), Event()
    original = trace._publish

    def pause(path, data):
        original(path, data)
        if path.suffix == ".zst":
            renamed.set()
            assert resume.wait(5)

    monkeypatch.setattr(trace, "_publish", pause)
    with trace.StepTraceWriter(tmp_path) as writer:
        for seq in range(1, 251):
            writer.write(state(seq))
        try:
            assert renamed.wait(5)
            assert trace.step_trace_progress(tmp_path) == 0
        finally:
            resume.set()
        writer.flush()
        assert trace.step_trace_progress(tmp_path) > 0
