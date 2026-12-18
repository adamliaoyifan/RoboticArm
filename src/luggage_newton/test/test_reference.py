from io import BytesIO
import json

import numpy as np
import pytest

from luggage_newton import assets, reference


def fixture(tmp_path, monkeypatch):
    info = dict(sha256={"box": "pin"}, cargo_shapes=[0], uld=["wall"], contact_max=512)
    monkeypatch.setattr(reference, "fixture", lambda *_: (info, {"kernel": "pin"}))
    monkeypatch.setattr(assets, "verify_assets", lambda _: assets.APPROVED_PACKAGE)
    hello = dict(assets_sha256=assets.APPROVED_PACKAGE, bridge=12, solver="SolverKamino", epoch=11, world="A", dt_ns=5000000,
                 release=reference.RELEASE, loaded=info["sha256"], kernels={"kernel": "pin"})
    manifest = dict(newton_assets_sha256=assets.APPROVED_PACKAGE, engine="newton", dt_ms=5, steps=2, pid=12, reference="kamino-raw-v1",
                    release=reference.RELEASE, exit_code=0, capture_complete=True,
                    teardown_exit_code=0, residuals_after=[])
    (tmp_path/"hello.json").write_text(json.dumps(hello))
    (tmp_path/"manifest.json").write_text(json.dumps(manifest))
    data = BytesIO()
    states = []
    for step in (1, 2):
        state = dict(world="A", seq=step, sim_ns=step*5000000, epoch=11, contacts=step-1,
                     pose=[0.]*6+[1.], twist=[0.]*6)
        row = np.zeros((1, 19), dtype="<f4")
        row[0,1] = 1
        row[0,15] = 78.4
        state["reference_sha256"] = reference.capture(
            data, state, row, lambda f, r, n: f.write(r[:n].tobytes()))
        states.append(json.dumps(state))
    (tmp_path/"steps.jsonl").write_text("\n".join(states))
    (tmp_path/"contacts.bin").write_bytes(data.getvalue())


def test_contact_and_empty_step(tmp_path, monkeypatch):
    fixture(tmp_path, monkeypatch)
    result = reference.audit(tmp_path, tmp_path)
    assert result["steps"] == 2 and result["contacts"] == result["loaded_rows"] == 1


@pytest.mark.parametrize("fault", ["missing", "cut", "duplicate", "reorder", "solver", "time", "state"])
def test_reject_incomplete_or_misattributed_stream(tmp_path, monkeypatch, fault):
    fixture(tmp_path, monkeypatch)
    raw = tmp_path/"contacts.bin"
    steps = tmp_path/"steps.jsonl"
    if fault == "missing":
        raw.unlink()
    elif fault == "cut":
        raw.write_bytes(raw.read_bytes()[:-1])
    elif fault == "duplicate":
        raw.write_bytes(raw.read_bytes()*2)
    elif fault == "solver":
        path = tmp_path/"hello.json"
        path.write_text(path.read_text().replace("SolverKamino", "SolverXPBD"))
    else:
        rows = [json.loads(s) for s in steps.read_text().splitlines()]
        if fault == "reorder":
            rows.reverse()
        elif fault == "time":
            rows[0]["sim_ns"] += 1
        else:
            rows[0]["pose"][0] += .1
        steps.write_text("\n".join(map(json.dumps, rows)))
    with pytest.raises((OSError, ValueError)):
        reference.audit(tmp_path, tmp_path)
