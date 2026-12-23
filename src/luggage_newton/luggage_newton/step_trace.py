"""Lossless step evidence. Only the watchdog reads an open trace.

A chunk becomes visible to progress after its data and rename are durable.
The close receipt binds the entire append-only index, including its tail.
"""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from io import BytesIO
import json
import os
from pathlib import Path
import subprocess
import time

try:
    import zstandard as zstd
except ImportError:  # Minimal installations and isolated Python workers.
    zstd = None


LEGACY = "steps.jsonl"
DIRECTORY = "steps.chunks"
INDEX = "steps_index.jsonl"
RECEIPT = "complete.json"
SCHEMA = "luggage.steps.zstd/1"
MAX_STEPS = 250
FLUSH_SECONDS = 5.


def _line(row):
    return (json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n").encode()


def _filename(number):
    return f"chunk_{number:06d}.jsonl.zst"


def _sync_dir(path):
    fd = os.open(path, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _publish(path, data):
    pending = path.with_suffix(path.suffix + ".tmp")
    with pending.open("xb") as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())
    pending.rename(path)
    _sync_dir(path.parent)


def _cli(option, data):
    result = subprocess.run(["/usr/bin/zstd", "-q", "-c", option], input=data,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if result.returncode:
        raise ValueError("STEP_ZSTD: " + result.stderr.decode(errors="replace"))
    return result.stdout


def _check_seq(state, expected):
    if not isinstance(state, dict) or type(state.get("seq")) is not int or state["seq"] != expected:
        raise ValueError(f"STEP_SEQUENCE: expected {expected}")


class StepTraceWriter:
    """Single writer for a fresh world. Exceptions still finalize accepted steps."""

    def __init__(self, world_dir):
        self.folder = Path(world_dir) / DIRECTORY
        self.compressor = zstd.ZstdCompressor(level=1) if zstd else None
        self.buffer = bytearray()
        self.steps = self.chunks = self.pending = 0
        self.index_hash = sha256()
        self.inflight = None

    def __enter__(self):
        if step_trace_present(self.folder.parent):
            raise FileExistsError("step trace already exists")
        self.folder.mkdir()
        _sync_dir(self.folder.parent)
        self.index = (self.folder / INDEX).open("xb")
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="step-trace")
        self.last_flush = time.monotonic()
        return self

    def write(self, state):
        if self.index.closed:
            raise ValueError("step trace is closed")
        if self.inflight is not None and self.inflight.done():
            self._wait()
        _check_seq(state, self.steps + 1)
        self.buffer.extend(_line(state))
        self.steps += 1
        self.pending += 1
        if self.pending == MAX_STEPS or time.monotonic() - self.last_flush >= FLUSH_SECONDS:
            self._submit()

    def _wait(self):
        if self.inflight is not None:
            self.inflight.result()
            self.inflight = None

    def _submit(self):
        # At most one chunk in flight plus the current buffer. Backpressure
        # stalls the bridge instead of dropping steps or growing a queue.
        self._wait()
        self.inflight = self.pool.submit(self._commit, self.buffer, self.pending, self.steps)
        self.buffer = bytearray()
        self.pending = 0
        self.last_flush = time.monotonic()

    def flush(self):
        if self.pending:
            self._submit()
        self._wait()

    def _commit(self, raw, count, last):
        data = self.compressor.compress(raw) if self.compressor else _cli("-1", raw)
        name = _filename(self.chunks)
        entry = dict(chunk_id=self.chunks, file=name, first_seq=last - count + 1,
                     last_seq=last, count=count, complete=True,
                     compressed_bytes=len(data), uncompressed_bytes=len(raw),
                     compressed_sha256=sha256(data).hexdigest(), uncompressed_sha256=sha256(raw).hexdigest())
        _publish(self.folder / name, data)
        if count < MAX_STEPS:
            _chunk(self.folder, entry)  # Verify the partial tail before indexing it.
        line = _line(entry)
        self.index.write(line)
        self.index.flush()
        os.fsync(self.index.fileno())
        self.index_hash.update(line)
        self.chunks += 1

    def __exit__(self, *exc):
        with self.index, self.pool:
            self.flush()
        receipt = dict(schema=SCHEMA, chunks=self.chunks, steps=self.steps,
                       index_sha256=self.index_hash.hexdigest())
        _publish(self.folder / RECEIPT, _line(receipt))


def _source(world_dir):
    legacy, chunks = Path(world_dir) / LEGACY, Path(world_dir) / DIRECTORY
    if legacy.is_symlink() or chunks.is_symlink():
        raise ValueError("STEP_TRACE_LINK")
    if legacy.exists():
        if chunks.exists():
            raise ValueError("AMBIGUOUS_STEP_TRACE")
        if not legacy.is_file():
            raise ValueError("INVALID_STEP_FILE")
        return legacy
    if chunks.exists():
        if not chunks.is_dir():
            raise ValueError("INVALID_STEP_DIRECTORY")
        return chunks
    return None


def step_trace_present(world_dir):
    return _source(world_dir) is not None


def step_trace_progress(world_dir):
    """Bytes of complete index entries (legacy: file size), never queued data."""
    source = _source(world_dir)
    if source is None:
        return 0
    if source.name == LEGACY:
        return source.stat().st_size
    index = source / INDEX
    if index.is_symlink():
        raise ValueError("STEP_TRACE_LINK")
    if not index.exists():
        return 0
    with index.open("rb") as stream:
        size = os.fstat(stream.fileno()).st_size
        # Ignore a partial final append. Writer entries fit in one KiB.
        start = max(0, size - 1024)
        stream.seek(start)
        tail = stream.read(size - start)
        end = tail.rfind(b"\n") + 1
        if not end:
            if start:
                raise ValueError("INVALID_STEP_INDEX: oversized entry")
            return 0
        last = json.loads(tail[:end - 1].rsplit(b"\n", 1)[-1])
        if (not isinstance(last, dict) or last.get("complete") is not True
                or type(last.get("chunk_id")) is not int
                or last.get("file") != _filename(last["chunk_id"])
                or (source / last["file"]).stat().st_size != last.get("compressed_bytes")):
            raise ValueError("INVALID_STEP_INDEX: latest chunk")
        return start + end


def _entries(folder):
    """Check the closed inventory before exposing any state, even to prefix readers."""
    index, receipt = folder / INDEX, folder / RECEIPT
    for path in (index, receipt):
        if path.is_symlink() or not path.is_file():
            raise ValueError(f"INCOMPLETE_STEP_TRACE: {path.name}")
    raw = index.read_bytes()
    if not raw.endswith(b"\n"):
        raise ValueError("INCOMPLETE_STEP_INDEX")
    entries = []
    steps = 0
    for number, line in enumerate(raw.splitlines()):
        row = json.loads(line)
        if (not isinstance(row, dict) or row.get("complete") is not True
                or any(type(row.get(k)) is not int for k in (
                    "chunk_id", "first_seq", "last_seq", "count", "compressed_bytes", "uncompressed_bytes"))
                or row["chunk_id"] != number or row.get("file") != _filename(number)
                or not 0 < row["count"] <= MAX_STEPS or row["first_seq"] != steps + 1
                or row["last_seq"] != steps + row["count"]
                or min(row["compressed_bytes"], row["uncompressed_bytes"]) <= 0):
            raise ValueError(f"INVALID_STEP_INDEX: chunk {number}")
        path = folder / row["file"]
        if path.is_symlink() or not path.is_file() or path.stat().st_size != row["compressed_bytes"]:
            raise ValueError(f"MISSING_OR_TRUNCATED_STEP_CHUNK: {path.name}")
        steps = row["last_seq"]
        entries.append(row)
    if {p.name for p in folder.iterdir()} != {INDEX, RECEIPT, *(r["file"] for r in entries)}:
        raise ValueError("UNINDEXED_STEP_FILE")
    expected = dict(schema=SCHEMA, chunks=len(entries), steps=steps, index_sha256=sha256(raw).hexdigest())
    if json.loads(receipt.read_bytes()) != expected:
        raise ValueError("STEP_INDEX_RECEIPT_MISMATCH")
    return entries


def _chunk(folder, entry):
    name = entry["file"]
    data = (folder / name).read_bytes()
    if len(data) != entry["compressed_bytes"] or sha256(data).hexdigest() != entry.get("compressed_sha256"):
        raise ValueError(f"STEP_COMPRESSED_DIGEST: {name}")
    if zstd:
        try:
            raw = zstd.ZstdDecompressor().decompress(
                data, max_output_size=entry["uncompressed_bytes"], allow_extra_data=False)
        except zstd.ZstdError as error:
            raise ValueError(f"STEP_ZSTD: {name}: {error}") from error
    else:
        raw = _cli("-d", data)
    if len(raw) != entry["uncompressed_bytes"] or sha256(raw).hexdigest() != entry.get("uncompressed_sha256"):
        raise ValueError(f"STEP_UNCOMPRESSED_DIGEST: {name}")
    if not raw.endswith(b"\n") or raw.count(b"\n") != entry["count"]:
        raise ValueError(f"STEP_CHUNK_COUNT: {name}")
    return raw


def _required(world_dir):
    source = _source(world_dir)
    if source is None:
        raise ValueError(f"NEWTON_MISSING_EVIDENCE: {LEGACY} or {DIRECTORY}")
    return source


def step_trace_files(world_dir):
    """World-relative evidence names, including both index and close receipt."""
    source = _required(world_dir)
    if source.name == LEGACY:
        return [LEGACY]
    return [f"{DIRECTORY}/{name}" for name in (INDEX, RECEIPT, *(r["file"] for r in _entries(source)))]


def _lines(world_dir):
    source = _required(world_dir)
    if source.name == LEGACY:
        with source.open("rb") as stream:
            yield from stream
    else:
        for entry in _entries(source):
            yield from BytesIO(_chunk(source, entry))


def iter_steps(world_dir):
    """Stream one-based states, validating each chunk and the actual record order."""
    for expected, line in enumerate(_lines(world_dir), 1):
        state = json.loads(line)
        _check_seq(state, expected)
        yield state


def restore_steps_jsonl(world_dir, out_path):
    """Export verified JSONL without modifying or shadowing the source trace."""
    out = Path(out_path)
    if out.resolve().is_relative_to(Path(world_dir).resolve()):
        raise ValueError("restore outside the recorded world")
    with out.open("xb") as stream:
        try:
            for expected, line in enumerate(_lines(world_dir), 1):
                _check_seq(json.loads(line), expected)
                stream.write(line)
        except BaseException:
            out.unlink()
            raise
