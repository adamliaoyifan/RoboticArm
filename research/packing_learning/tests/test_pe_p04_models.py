import json

import pytest
import torch
from safetensors.torch import save

from packing_ml.contract import DEPLOY_GEOMETRY, digest, encode, public_row, tensors
from packing_ml.export import export, load_model
from packing_ml.export.check import check
from packing_ml.fixtures import train


@pytest.fixture
def release(tmp_path):
    training = tmp_path / "training"
    out = tmp_path / "release"
    train("WA", DEPLOY_GEOMETRY, training)
    export(training / "training.json", out)
    return out / "model.safetensors"


def test_fixture_inverts_order_for_each_independent_window(release, tmp_path):
    second = tmp_path / "second"
    train("WB", DEPLOY_GEOMETRY, second)
    out = tmp_path / "WB"
    export(second / "training.json", out)
    other = out / "model.safetensors"
    reports = [check(path, path.with_name("vectors.json"), DEPLOY_GEOMETRY, "cpu", False)
               for path in (release, other)]
    assert reports[0]["receipt"]["weights_sha256"] != reports[1]["receipt"]["weights_sha256"]
    windows = json.loads(release.with_name("vectors.json").read_bytes())["windows"]
    assert len(windows) == 16
    assert len({sum(w["valid"]) for w in windows}) > 1
    for i, window in enumerate(windows):
        valid = [j for j, value in enumerate(window["valid"]) if value]
        ordered = sorted(valid, key=lambda j: window["features"][j][0])
        for report, direction in zip(reports, (1, -1)):
            comparison = report["comparisons"][i]
            assert comparison["max_abs_error"] <= 1e-5
            assert comparison["first"] == window["ids"][ordered[::direction][0]]
            assert sorted(valid, key=lambda j: -comparison["scores"][j]) == ordered[::direction]
            assert all(s is None for s, ok in zip(comparison["scores"], window["valid"]) if not ok)


@pytest.mark.parametrize("key,value", [
    ("geometry", "0" * 64), ("features", "position-v2"), ("normalization", "minmax"),
    ("columns", ["y_container_m", "x_container_m", "z_container_m", "swapped_xy"]),
    ("architecture", "unknown"), ("weights_sha256", "1" * 64), ("source_sha256", "2" * 64),
])
def test_reject_altered_manifest(release, key, value):
    path = release.with_name("model.json")
    metadata = json.loads(path.read_bytes())
    metadata[key] = value
    path.write_bytes(encode(metadata))
    with pytest.raises(ValueError, match="mismatch"):
        load_model(release, DEPLOY_GEOMETRY, "cpu")


@pytest.mark.parametrize("bad", [
    torch.zeros(4), torch.zeros((1, 4), dtype=torch.float16), torch.full((1, 4), torch.nan)
])
def test_reject_bad_weight_even_with_consistent_hashes(release, bad):
    path = release.with_name("model.json")
    metadata = json.loads(path.read_bytes())
    metadata.pop("weights_sha256")
    payload = save({"weight": bad}, metadata={"contract_sha256": digest(encode(metadata))})
    release.write_bytes(payload)
    path.write_bytes(encode(dict(metadata, weights_sha256=digest(payload))))
    with pytest.raises(ValueError, match="weight"):
        load_model(release, DEPLOY_GEOMETRY, "cpu")


def test_wrong_scene_and_altered_vectors(release):
    with pytest.raises(ValueError, match="geometry"):
        load_model(release, "0" * 64, "cpu")
    path = release.with_name("vectors.json")
    path.write_bytes(path.read_bytes() + b" ")
    with pytest.raises(ValueError, match="reference digest"):
        check(release, path, DEPLOY_GEOMETRY, "cpu", False)


def test_absolute_metres_and_unknown_support_exclude_hidden_inputs():
    observation = dict(center_container_m=[-.41, .23, .65], orientation="wdh",
                       present=True, support_known=True, future=["a"], ground_truth={"mass": 4})
    assert public_row(observation) == ([-.41, .23, .65, 0], True)
    observation.update(future=["b", "c"], ground_truth={"mass": 1})
    assert public_row(observation) == ([-.41, .23, .65, 0], True)
    observation.update(center_container_m=[-.41, .23, .89], orientation="dwh")
    assert public_row(observation) == ([-.41, .23, .89, 1], True)
    assert public_row(dict(observation, support_known=False)) == ([0.] * 4, False)
    assert public_row(dict(present=False)) == ([0.] * 4, False)


@pytest.mark.parametrize("row,mask", [([1., 2., float("nan"), 0], True), ([1., 2., 3., 1], False),
                                       ([1., 2., 3., 1], 1), ([1., 2., 3., 2], True)])
def test_fail_closed_on_invalid_inputs(row, mask):
    with pytest.raises(ValueError):
        tensors([dict(ids=["only"], features=[row], valid=[mask])], "cpu")
