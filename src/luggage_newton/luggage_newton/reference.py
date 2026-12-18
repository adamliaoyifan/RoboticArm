"""Per-step Newton contact evidence. Stored out of band, never sent to planning."""
from hashlib import sha256
from io import BytesIO
import json
import struct

import numpy as np

from .inputs import RELEASE, fixture


HEADER = struct.Struct("<QQQII")
COLUMNS = 19
LIMIT = 1024**3


def capture(stream, state, contacts, record_contacts):
    data = BytesIO()
    data.write(HEADER.pack(state["epoch"], state["seq"], state["sim_ns"],
                           state["contacts"], COLUMNS))
    data.write(np.asarray(state["pose"] + state["twist"], dtype="<f4").tobytes())
    record_contacts(data, contacts, state["contacts"])
    raw = data.getbuffer()
    if stream.tell() + len(raw) > LIMIT:
        raise ValueError("Newton reference storage limit")
    if stream.write(raw) != len(raw):
        raise IOError("incomplete Newton reference write")
    return sha256(raw).hexdigest()


def validate_rows(rows, shape_count, cargo_count=1):
    ids = rows[:, :2]
    if (not np.isfinite(rows).all() or np.any(ids != np.floor(ids))
            or np.any(ids < 0) or np.any(ids >= shape_count)
            or np.any(((ids >= 0) & (ids < cargo_count)).sum(axis=1) < 1)):
        raise ValueError("invalid fixture contact")


def read_step(stream, state, shape_count, capacity, cargo_count=1):
    n = state["contacts"]
    if type(n) is not int or not 0 <= n <= capacity:
        raise ValueError("bad reference count")
    raw = stream.read(HEADER.size + (13 + COLUMNS*n)*4)
    if sha256(raw).hexdigest() != state["reference_sha256"]:
        raise ValueError(f"missing or changed reference step {state['seq']}")
    if HEADER.unpack_from(raw) != (state["epoch"], state["seq"], state["sim_ns"], n, COLUMNS):
        raise ValueError("wrong reference header")
    data = np.frombuffer(raw, dtype="<f4", offset=HEADER.size)
    if (len(data) != 13 + COLUMNS*n or not np.isfinite(data[:13]).all()
            or not np.array_equal(data[:13], state["pose"] + state["twist"])):
        raise ValueError("wrong reference state")
    rows = data[13:].reshape(n, COLUMNS)
    validate_rows(rows, shape_count, cargo_count)
    return rows


def audit(run, assets):
    manifest = json.loads((run/"manifest.json").read_bytes())
    hello = json.loads((run/"hello.json").read_bytes())
    from .assets import require_release, verify_recorded_release
    verify_recorded_release(manifest, hello)
    require_release(assets, manifest["newton_assets_sha256"])
    ms = manifest["dt_ms"]
    info, kernels = fixture(assets, ms)
    if (manifest["engine"] != "newton" or manifest.get("reference") != "kamino-raw-v1"
            or manifest["release"] != RELEASE or hello["release"] != RELEASE
            or hello["loaded"] != info["sha256"] or hello["kernels"] != kernels
            or hello["solver"] != "SolverKamino" or hello["bridge"] != manifest["pid"]
            or not manifest["capture_complete"] or manifest["exit_code"] != 0
            or manifest["teardown_exit_code"] != 0 or manifest["residuals_after"]
            or hello["dt_ns"] != ms * 1000000 or info["cargo_shapes"] != [0]):
        raise ValueError("unverified Newton source")
    shape_count = len(info["uld"]) + 1
    steps = contacts = loaded = 0
    with (run/"contacts.bin").open("rb") as stream, (run/"steps.jsonl").open() as records:
        for steps, line in enumerate(records, 1):
            state = json.loads(line)
            if (state["world"] != hello["world"] or state["epoch"] != hello["epoch"]
                    or state["seq"] != steps or state["sim_ns"] != steps * hello["dt_ns"]):
                raise ValueError("wrong reference session or time")
            rows = read_step(stream, state, shape_count, info["contact_max"])
            contacts += len(rows)
            loaded += int(np.count_nonzero(np.linalg.norm(rows[:,13:16], axis=1) > 1e-6))
        size = stream.tell()
        if not loaded or steps != manifest["steps"] or stream.read(1) or size > LIMIT:
            raise ValueError("incomplete contact stream")
    extra = {}
    if manifest.get("stage") == "09a" or "pickup_loaded" in hello:
        from .pickup_audit import check_lifecycle
        extra = check_lifecycle(run, hello, info)
    if manifest.get("runtime_audit") == 1:
        from .runtime_audit import check_counts
        arrivals = len(extra.get("trajectories", {})) - 1 if extra else 0
        extra["runtime_counts"] = check_counts(run, hello, arrivals)
    return dict(**extra, scope="Newton A fixture", steps=steps, contacts=contacts, loaded_rows=loaded,
                bytes=size, bytes_per_sim_second=size*1000/(ms*steps))
