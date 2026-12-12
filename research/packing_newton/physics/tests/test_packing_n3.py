"""Use an installed wheel, real C2 offline receipt, and one CUDA device."""

from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path

import numpy as np
import pytest

from packing_newton.device import Rejection
from packing_newton.physics import ReleaseBatch, Trace, compare, load_actions, score
from packing_newton.physics.verify import save_trace


@pytest.fixture(scope="module")
def manifest():
    return Path(os.environ["PACKING_N3_INPUT"])


@pytest.fixture(scope="module")
def actions(manifest):
    return load_actions(manifest)


@pytest.fixture(scope="module")
def mixed(actions):
    return ReleaseBatch(actions).run(actions)


def test_fitted_pose_is_consumed(manifest, tmp_path):
    for relative in ["input.json", "result.json", *(f"F{i}/reconstruction.json" for i in range(4))]:
        path = tmp_path / relative
        path.parent.mkdir(exist_ok=True)
        path.write_bytes((manifest.parent / relative).read_bytes())
    receipt = json.loads((tmp_path / "result.json").read_text())
    case = next(c for c in receipt["cases"] if c["case_id"] == "F1")
    fit = tmp_path / "F1/reconstruction.json"
    reconstruction = json.loads(fit.read_text())
    left = reconstruction["objects"]["left"]["rigid_body"]
    for delta, reason in [(.00005, None), (.001, "fit_out_of_bounds")]:
        left["center_container"][0] = -.48 + delta
        fit.write_text(json.dumps(reconstruction))
        with pytest.raises(Rejection) as exc:
            load_actions(tmp_path / "input.json")
        assert exc.value.reason == "reconstruction_hash"
        case["reconstruction_sha256"] = hashlib.sha256(fit.read_bytes()).hexdigest()
        (tmp_path / "result.json").write_text(json.dumps(receipt))
        if reason:
            with pytest.raises(Rejection) as exc:
                load_actions(tmp_path / "input.json")
            assert exc.value.reason == reason
        else:
            action = load_actions(tmp_path / "input.json")[1]
            assert action.old[0].center_container[0] == -.48 + delta
    (tmp_path / "input.json").write_bytes(manifest.read_bytes() + b" ")
    with pytest.raises(Rejection) as exc:
        load_actions(tmp_path / "input.json")
    assert exc.value.reason == "manifest_mismatch"


def test_attachment_and_free_release(actions, mixed):
    floor, push = actions[0], actions[-1]
    tool, attached, velocity = floor.attachment()
    assert len(tool) == 73
    assert np.allclose(tool[30], [0., -.22, .785])
    assert np.allclose(attached[:, 2], tool[:, 2] - .11)
    assert np.allclose(velocity, 0.)
    assert np.allclose(mixed[0].poses[0, -1], attached[-1])
    assert np.allclose(mixed[-1].speeds[0, -1], [1.2, 0., 0., 0., 0., 0.])
    assert np.allclose(mixed[-1].poses[0, -1], push.attachment()[1][-1])
    fall = mixed[-2]
    assert fall.poses.shape == (1201, 1, 7)
    assert fall.speeds[24, -1, 2] == pytest.approx(-.981, abs=1e-4)
    assert fall.poses[0, -1, 2] - fall.poses[-1, -1, 2] > .20
    assert fall.contacts[-1, 0, -1]
    assert mixed[-1].poses[-1, 0, 0] > .240


def test_world_restore_and_order(actions, mixed):
    order = (actions[-1], actions[0])
    batch = ReleaseBatch(order)
    for invalid in (order[:1], order[::-1]):
        with pytest.raises(ValueError):
            batch.run(invalid)
    moved, untouched = batch.run((order[0].shifted(-.01, 0.), order[1]))
    assert moved.poses[0, -1, 0] == pytest.approx(-.235)
    assert compare(mixed[0], untouched)["passed"]
    push, floor = batch.run(order)
    assert compare(mixed[-1], push)["passed"] and compare(mixed[0], floor)["passed"]
    single = ReleaseBatch([order[0]])
    assert compare(push, single.run([order[0]])[0])["passed"]


def test_support_and_next_target(actions, mixed):
    outcomes = [score(a, t) for a, t in zip(actions, mixed, strict=True)]
    assert [o["success"] for o in outcomes] == [True] * 5 + [False] * 2
    assert outcomes[2]["supporters"] == [0, 1]
    assert outcomes[2]["support_ratio"] > .99
    assert [o["next_open"] for o in outcomes[3:5]] == [True, False]
    assert "target" in outcomes[-2]["failures"]
    assert "neighbour" in outcomes[-1]["failures"]
    stack = mixed[2]
    missing = replace(stack, contacts=stack.contacts.copy())
    missing.contacts[:, -2, -1] = False
    assert "support" in score(actions[2], missing)["failures"]
    assert not compare(stack, missing)["same_contacts"]


@pytest.mark.parametrize("axis,limit", [(0, .02), (3, .05)])
def test_settle_window_includes_every_body(actions, mixed, axis, limit):
    stack = replace(mixed[2], speeds=mixed[2].speeds.copy())
    stack.speeds[-122, 0, axis] = limit * 1.1
    assert score(actions[2], stack)["settled"]
    stack.speeds[-121, 0, axis] = limit * 1.1
    assert "unsettled" in score(actions[2], stack)["failures"]
    stack.speeds[-1, 0, axis] = np.nan
    with pytest.raises(ValueError):
        score(actions[2], stack)


def test_old_motion_can_fail_before_return(actions, mixed):
    trace = replace(mixed[2], poses=mixed[2].poses.copy())
    trace.poses[25, 0, 0] += .011
    assert "neighbour" in score(actions[2], trace)["failures"]
    trace.poses[25, 0, :3] = mixed[2].poses[25, 0, :3]
    trace.poses[25, 0, 3:] = [0., 0., np.sin(np.radians(2)), np.cos(np.radians(2))]
    assert "neighbour" in score(actions[2], trace)["failures"]


@pytest.mark.parametrize(("center", "face"), [
    ((0., .50, .65), "chamfer"),
    ((.58, 0., .65), "+x"),
    ((0., 0., 2.04), "ceiling"),
])
def test_replay_transient_corner_crossing(actions, mixed, center, face, tmp_path):
    action = actions[0]
    bad = replace(mixed[0], poses=mixed[0].poses.copy())
    bad.poses[110, 0, :3] = center
    outcome = score(action, bad)
    assert outcome["failures"] == ["outside_hull"]
    assert outcome["closest"] == {"step": 110, "body": 0, "face": face}
    path = tmp_path / "trace.npz"
    metadata = save_trace(path, action, bad)
    assert metadata["bytes"] < 128 * 1024**2
    with np.load(path, allow_pickle=False) as saved:
        replay = Trace(saved["poses"], saved["speeds"], saved["contacts"])
        assert score(action, replay) == outcome
