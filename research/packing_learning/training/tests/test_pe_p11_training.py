from pathlib import Path

import pytest
from safetensors.torch import load
import torch

from packing_ml.contract import decode, tensors
from packing_ml.training import run
from packing_ml.training.environment import batch, valid_choice, validate_config, validate_step


def control():
    return decode((Path(__file__).parents[2] / "fixtures/train/control.json").read_bytes())


@pytest.mark.parametrize("collision", ["train", "calibration", "reserved"])
def test_no_layout_family_reuse(collision):
    config = control()
    duplicate = "Q" if collision == "reserved" else config[collision][0]["family"]
    config["calibration"][-1]["family"] = duplicate
    with pytest.raises(ValueError, match="duplicate"):
        validate_config(config)


def test_public_window_and_mask_match():
    w = dict(ids=["a", "b"], features=[[.1, .2, .65, 0], [.4, .3, .65, 1]], valid=[True, False])
    assert all(torch.equal(x, y) for x, y in zip(batch([w]), tensors([w], "cpu")))
    assert valid_choice(w, 0) == "a"
    with pytest.raises(ValueError):
        valid_choice(w, 1)
    with pytest.raises(ValueError):
        batch([dict(w, valid=[False, False])])


@pytest.mark.parametrize("end,timeout", [(True, False), (False, True)])
def test_terminal_requires_evidence(end, timeout):
    reply = dict(reward=1., terminated=end, truncated=timeout, solver=None, physics_steps=0)
    with pytest.raises(ValueError, match="missing final"):
        validate_step(reply, False)
    reply["final_observation"] = {"x": 0}
    validate_step(reply, False)
    with pytest.raises(ValueError, match="no physical step"):
        validate_step(reply, True)


def test_checkpoint_resume_repeats_without_resampling_prefix(tmp_path):
    config = control()
    first = run(config, tmp_path / "prefix")
    assert first["physics_steps"] == 0
    checkpoint = Path(first["checkpoint"])
    results = []
    for directory in ("A", "B"):
        out = tmp_path / directory
        resumed = run(config, out, checkpoint)
        assert [row["update"] for row in resumed["updates"]] == [1, 2, 3, 4]
        assert all(row["samples"] == 256 and row["grad_norm"] > 0 and row["actor_max_delta"] > 0
                   for row in resumed["updates"])
        trace = [decode(line) for line in (out / "transitions.jsonl").read_bytes().splitlines()]
        assert [(t["tick"], t["world"]) for t in trace] == [
            (tick, world) for tick in range(64, 128) for world in range(8)]
        results.append(load((out / "checkpoint.safetensors").read_bytes()))
    assert all(torch.equal(value, results[1][key]) for key, value in results[0].items())
