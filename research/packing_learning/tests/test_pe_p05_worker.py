import json
from pathlib import Path
import select
import shutil
import subprocess
import sys

import pytest
import torch

from packing_ml.contract import DEPLOY_GEOMETRY, encode
from packing_ml.export import Ranker, export
from packing_ml.fixtures import train
from packing_ml.serve import MAX_PACKET_BYTES, rank


REQUEST = dict(type="rank", request_id="one", window="hash", ids=["left", "right"],
               features=[[-.2, 0, .65, 0], [.2, 0, .65, 1]], valid=[True, True])


@pytest.fixture(scope="module")
def model(tmp_path_factory):
    base = tmp_path_factory.mktemp("model")
    train("WA", DEPLOY_GEOMETRY, base / "training")
    export(base / "training" / "training.json", base / "WA")
    return base / "WA"


def command(folder):
    return [str(Path(sys.executable).with_name("packing-ml")), "serve",
            "--weights", str(folder / "model.safetensors"), "--geometry", DEPLOY_GEOMETRY]


def read_message(worker):
    assert select.select([worker.stdout], [], [], 10)[0], "worker reply timeout"
    return json.loads(worker.stdout.readline())


def test_session_pins_loaded_bytes_and_exits_on_eof(model, tmp_path):
    folder = shutil.copytree(model, tmp_path / "copy")
    with subprocess.Popen(command(folder), stdin=subprocess.PIPE, stdout=subprocess.PIPE) as worker:
        try:
            ready = read_message(worker)
            assert ready["type"] == "ready"
            assert ready["receipt"]["source"]["model"] == "WA"
            (folder / "model.safetensors").write_bytes(b"replacement")
            for request_id in ("a", "b"):
                worker.stdin.write(encode(dict(REQUEST, request_id=request_id)) + b"\n")
                worker.stdin.flush()
                reply = read_message(worker)
                assert reply["request_id"] == request_id and reply["window"] == REQUEST["window"]
                assert reply["ids"] == REQUEST["ids"]
                assert reply["scores"] == pytest.approx([.2, -.2])
            worker.stdin.close()
            assert worker.wait(timeout=5) == 0
        finally:
            if worker.poll() is None:
                worker.kill()
    fresh = subprocess.run(command(folder), input=b"", capture_output=True, timeout=10)
    assert fresh.returncode == 2
    assert json.loads(fresh.stdout)["type"] == "error"
    assert "digest mismatch" in json.loads(fresh.stdout)["error"]


@pytest.mark.parametrize("change", [
    {"ids": ["left", "left"]}, {"ids": []}, {"ids": ["left"]}, {"valid": [True, False]},
    {"features": [[.2, 0, .65, 0], [float("inf"), 0, .65, 1]]}, {"window": ""},
    {"future": ["unexpected"]}, {"request_id": 1},
])
def test_invalid_packet_does_not_return_scores(change):
    with pytest.raises(ValueError):
        rank(Ranker(torch.ones((1, 4)), {"device": "cpu"}), dict(REQUEST, **change))


def test_oversize_packet_closes_session(model):
    reply = subprocess.run(command(model), input=b" " * MAX_PACKET_BYTES + b"\n",
                           capture_output=True, timeout=10)
    assert reply.returncode == 2
    ready, error = map(json.loads, reply.stdout.splitlines())
    assert ready["type"] == "ready"
    assert error == {"type": "error", "error": "oversize or truncated request"}
