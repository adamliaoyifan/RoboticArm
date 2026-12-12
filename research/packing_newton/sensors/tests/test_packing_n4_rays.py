"""Run against Humble or the installed wheel, using PACKING_N4_INPUT from N3."""

from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
from types import SimpleNamespace

import numpy as np
import pytest

try:
    from packing_newton.sensors import handoff, render
except ModuleNotFoundError as error:
    if error.name != "packing_newton":
        raise
    from research.packing_newton.sensors import handoff, render


@pytest.fixture(scope="module")
def reference(tmp_path_factory):
    root = tmp_path_factory.mktemp("ref")
    handoff.export_reference(Path(os.environ["PACKING_N4_INPUT"]), root)
    return root / "input.json"


@pytest.fixture(scope="module")
def replay(reference, tmp_path_factory):
    root = tmp_path_factory.mktemp("live")
    report = {}
    handoff.verify_n4(SimpleNamespace(manifest=reference, out=root), report)
    (root / "result.json").write_text(json.dumps(dict(report, passed=True)))
    return root


@pytest.fixture(scope="module")
def planes(reference):
    return handoff.read_worlds(reference)["F0-floor"].planes


def test_closest_oriented_hit_shadows_far_box_and_floor(planes):
    origin = (0., 0., 1.5)
    poses = np.array([[0., 0., .7, 0., 0., 0., 1.],
                      [0., 0., 1., 0., 0., np.sqrt(.5), np.sqrt(.5)]])
    sizes = np.array([[.2, .2, .1], [.1, .4, .2]])
    # The rotated upper box extends 20 cm in X and only 5 cm in Y.
    beams = [[0, 0, -1], [.1, 0, -.4], [0, .1, -.4], [0., 0., 1.]]
    for order in ([0, 1], [1, 0]):
        xyz, shell = render.first_returns(origin, beams, planes, poses[order], sizes[order])
        assert xyz.tolist() == [[0, 0, -400000], [100000, 0, -400000],
                                [0, 242500, -970000], [0, 0, 617000]]
        assert shell.tolist() == [0, 0, 1, 1]


def test_no_echo_is_not_a_free_ray_and_chamfer_clips_the_range(planes):
    origin = (0., 0., .715)
    beams = [[0., 1., 0.], [0., 0., -1.]]
    empty = (np.empty((0, 7)), np.empty((0, 3)))
    xyz, shell = render.first_returns(origin, beams, planes, *empty)
    assert xyz.tolist() == [[0, 767500, 0], [0, 0, -185000]]
    assert shell.tolist() == [1, 1]
    xyz, shell = render.first_returns(origin, beams, planes, *empty, max_range_m=.1)
    assert xyz.shape == (0, 3) and shell.shape == (0,)


@pytest.mark.parametrize("origin,beam,quat,width", [
    ((1., 0., 1.), [0, 0, -1], 1., .1),
    ((0., 0., 1.), [0, 0, 0], 1., .1),
    ((0., 0., 1.), [0, 0, -1], 0., .1),
    ((0., 0., 1.), [0, 0, -1], 1., -.1),
    ((0., np.nan, 1.), [0, 0, -1], 1., .1),
    ((0., 0., .7), [0, 0, -1], 1., .1),
])
def test_invalid_geometry_rejected(planes, origin, beam, quat, width):
    with pytest.raises(ValueError):
        render.first_returns(origin, [beam], planes, [[0, 0, .7, 0, 0, 0, quat]], [[width, .1, .1]])


def test_reordered_restored_and_forked_scans(reference, replay):
    original = handoff.read_rays(reference)
    actual = handoff.read_rays(reference, replay)
    assert tuple(original) == tuple(actual) == handoff.ACTIONS
    for key in actual:
        assert [f.stamp_ns for f in actual[key]] == [1_000_000_000, 6_300_000_000, 7_300_000_000]
        for ref, frame in zip(original[key], actual[key], strict=True):
            assert ref.origin_container == frame.origin_container
            assert np.array_equal(ref.points_um, frame.points_um)
            assert np.array_equal(ref.structure_terminal, frame.structure_terminal)
    before, after, _ = actual["F0-floor"]
    assert before.structure_terminal.all() and not after.structure_terminal.all()
    assert before.points_um.shape == (258 * 268, 3)
    assert before.points_um[0].tolist() == [-1240000, -200000, -920000]
    assert before.points_um[-1].tolist() == [45000, 1135000, -920000]
    a, b = actual["F3-open"], actual["F3-blocked"]
    assert np.array_equal(a[0].points_um, b[0].points_um)
    assert np.array_equal(a[0].structure_terminal, b[0].structure_terminal)
    assert not np.array_equal(a[1].points_um, b[1].points_um)
    assert not np.array_equal(a[2].points_um, b[2].points_um)


def test_future_recorded_points_and_clock_cannot_replace_return_scans(reference, tmp_path):
    source = shutil.copytree(reference.parent / "source", tmp_path / "source")
    result = source / "result.json"
    receipt = json.loads(result.read_bytes())
    trace = next(c["trace"] for c in receipt["cases"]
                 if c["batch"] == "mixed" and c["action"] == "F3-open")
    path = source / trace["file"]
    with np.load(path, allow_pickle=False) as old:
        values = dict(old)
    # Put polluted samples in the *consumed* trace archive and re-seal it.
    np.savez_compressed(path, **values, stamp_ns=[1, 999999999999, 0],
                        points_um=np.full((3, 69144, 3), -1, dtype=np.int32))
    trace.update(sha256=sha256(path.read_bytes()).hexdigest(), bytes=path.stat().st_size)
    result.write_text(json.dumps(receipt))
    out = tmp_path / "ref"
    out.mkdir()
    handoff.export_reference(result, out)
    assert json.loads((out / "input.json").read_bytes())["cases"] == json.loads(reference.read_bytes())["cases"]


@pytest.mark.parametrize("leaf", ["restore/input.json", "colliders.npz", "mixed-F3-blocked.npz"])
def test_tampered_source_is_rejected(reference, tmp_path, leaf):
    source = shutil.copytree(reference.parent / "source", tmp_path / "source")
    path = source / leaf
    path.write_bytes(path.read_bytes() + b" ")
    shutil.copy(reference, tmp_path)
    with pytest.raises(ValueError, match="hash mismatch"):
        handoff.read_worlds(tmp_path / "input.json")


def test_swapped_f3_traces_with_updated_hash_rejected(reference, tmp_path):
    source = shutil.copytree(reference.parent / "source", tmp_path / "source")
    receipt = json.loads((source / "result.json").read_bytes())
    actions = {c["action"]: c for c in receipt["cases"] if c["batch"] == "mixed"}
    a, b = actions["F3-open"]["trace"], actions["F3-blocked"]["trace"]
    shutil.copyfile(source / b["file"], source / a["file"])
    a.update(sha256=b["sha256"], bytes=b["bytes"])
    (source / "result.json").write_text(json.dumps(receipt))
    out = tmp_path / "out"
    out.mkdir()
    with pytest.raises(ValueError, match="release identity"):
        handoff.export_reference(source / "result.json", out)


@pytest.mark.parametrize("field", ["stamp_ns", "origin_container", "points_um", "structure_terminal"])
def test_changed_replay_payload_even_with_updated_archive_hash(reference, replay, tmp_path, field):
    report = json.loads((replay / "result.json").read_bytes())
    case = report["cases"]["F0-floor"]
    with np.load(replay / case["file"], allow_pickle=False) as archive:
        values = dict(archive)
    if field == "stamp_ns":
        values[field][1] = values[field][0]
    elif field == "origin_container":
        values[field][1, 0] += .01
    else:
        values[field].flat[0] ^= 1
    path = tmp_path / case["file"]
    np.savez_compressed(path, **values)
    case["sha256"] = sha256(path.read_bytes()).hexdigest()
    (tmp_path / "result.json").write_text(json.dumps(report))
    with pytest.raises(ValueError, match="frame|digest"):
        handoff.read_rays(reference, tmp_path)


def test_missing_or_wrong_replay_never_reads_reference_as_fallback(reference, replay, tmp_path):
    report = json.loads((replay / "result.json").read_bytes())
    path = tmp_path / "result.json"
    path.write_text(json.dumps(report))
    with pytest.raises(FileNotFoundError):
        handoff.read_rays(reference, path)
    report["manifest_sha256"] = "0" * 64
    path.write_text(json.dumps(report))
    with pytest.raises(ValueError, match="replay identity"):
        handoff.read_rays(reference, tmp_path)


def test_replay_works_without_any_reference_ray_files(reference, replay, tmp_path):
    shutil.copytree(reference.parent / "source", tmp_path / "source")
    manifest = Path(shutil.copy(reference, tmp_path))
    assert tuple(handoff.read_rays(manifest, replay)) == handoff.ACTIONS
    with pytest.raises(FileNotFoundError):
        handoff.read_rays(manifest)


@pytest.mark.parametrize("change", ["passed", "geometry", "duplicate", "missing"])
def test_incomplete_or_invalid_n3_cannot_seal_a_reference(reference, tmp_path, change):
    source = shutil.copytree(reference.parent / "source", tmp_path / "source")
    result = source / "result.json"
    receipt = json.loads(result.read_bytes())
    mixed = next(c for c in receipt["cases"] if c["batch"] == "mixed")
    if change == "passed":
        receipt["passed"] = False
    elif change == "geometry":
        receipt["hull"]["planes"][6][3] += .01
    elif change == "duplicate":
        receipt["cases"].append(mixed)
    else:
        receipt["cases"].remove(mixed)
    result.write_text(json.dumps(receipt))
    out = tmp_path / "ref"
    out.mkdir()
    with pytest.raises(ValueError, match="N3"):
        handoff.export_reference(result, out)
    assert not (out / "input.json").exists()
