"""N4 Humble boundary tests using the installed O core and a small synthetic hull."""
from dataclasses import asdict, replace
from hashlib import sha256
import json
import pickle
import subprocess
from types import SimpleNamespace

from luggage_description.container_geometry import normalize_descriptor
from luggage_mapping.observer import ObserverConfiguration
from luggage_msgs.msg import SurfaceContractV2
import numpy as np
import pytest
from rclpy.serialization import deserialize_message
import yaml

from research.packing_newton.sensors.observer.capture import capture, capture_native, prepare


@pytest.fixture(scope='module')
def context(tmp_path_factory):
    descriptor = normalize_descriptor(dict(length=.4, width=.4, floor_z=.53, ceiling_z=.93))
    scene = dict(geometry_descriptor=descriptor.descriptor(), sha256='a' * 64)
    ctx = prepare(scene, tmp_path_factory.mktemp('observer') / 'build')
    return pickle.loads(pickle.dumps(ctx))


@pytest.fixture
def frames():
    # Each view looks down at a new occupied endpoint and a labeled structure
    # terminal. Later rays do not reach the first occluded cell.
    return [SimpleNamespace(stamp_ns=stamp, origin_container=(x, .005, .895),
                points_um=np.array([[0, 0, -120000], [0, 60000, -280000]], dtype=np.int32),
                structure_terminal=np.array([0, 1], dtype=np.uint8))
            for stamp, x in zip((1_000_000_000, 6_300_000_000, 7_300_000_000),
                                (-.095, .005, .105))]


def test_three_views_preserve_occupied_and_occluded_cells(context, frames, tmp_path):
    cfg = ObserverConfiguration.load(context.geometry, context.config)
    assert cfg.resolution_m == context.resolution_m == .01
    out = tmp_path / 'first'
    snapshots = list(capture(context, frames, out))
    assert len(snapshots) == 3
    for i, snapshot in enumerate(snapshots):
        step = out / str(i)
        receipt = yaml.safe_load((step / 'receipt.yaml').read_bytes())
        trace = json.loads((step / 'trace.json').read_bytes())
        assert receipt['status'] == 'INTEGRATED' and receipt['accepted_points'] == 2
        assert receipt['hit_keys'] == 1 and receipt['free_keys'] > 0
        assert trace['source'] == asdict(snapshot.source)
        assert trace['frame']['rays_sha256'] == sha256((step / 'rays.bin').read_bytes()).hexdigest()
        assert snapshot.source.config_digest == cfg.config_digest == receipt['config_digest']
        assert snapshot.source.geometry_hash == cfg.descriptor()['geometry_hash']
        assert snapshot.source.last_integrated_stamp_ns == frames[i].stamp_ns
        assert snapshot.source.observed_revision == snapshot.source.map_revision == i + 1
        states = np.frombuffer(snapshot.volume.states, np.uint8).reshape(cfg.dimensions_xyz[::-1])
        sources = np.frombuffer(snapshot.volume.evidence_sources, np.uint8).reshape(states.shape)
        assert (states == 2).sum() == i + 1
        assert states[24, 20, 10] == 2 and sources[24, 20, 10] == 1
        assert states[30, 20, 10] == 1 and sources[30, 20, 10] == 1
        assert states[21, 20, 10] == 0 and sources[21, 20, 10] == 0
    assert json.loads((out / 'result.json').read_bytes())['passed']
    # CDR alignment bytes can differ between serializations of the same typed fields.
    for first, reset in zip(snapshots, capture(context, frames, tmp_path / 'reset'), strict=True):
        assert first.source == reset.source and first.volume == reset.volume
        assert first.surface.identity == reset.surface.identity
        assert (deserialize_message(first.surface.surface_cdr, SurfaceContractV2)
                == deserialize_message(reset.surface.surface_cdr, SurfaceContractV2))
    with pytest.raises(FileExistsError):
        next(capture(context, frames, out))


@pytest.mark.parametrize('invalid,error', [
    ('empty', 'THREE_FRAMES'), ('missing', 'THREE_FRAMES'), ('duplicate', 'STAMP_ORDER'),
    ('reversed', 'STAMP_ORDER'), ('empty_scan', 'INVALID_RAYS'), ('labels', 'INVALID_RAYS'),
    ('float', 'INVALID_RAYS'), ('identity', 'BUILD_MISMATCH'), ('config', 'CONFIG_MISMATCH'),
    ('no_return', 'NO_VALID_POINTS'), ('no_keys', 'NO_OBSERVED_CELLS'),
])
def test_reject_before_consuming_first_snapshot(context, frames, tmp_path, invalid, error):
    if invalid == 'empty':
        frames.clear()
    elif invalid == 'missing':
        frames.pop()
    elif invalid == 'duplicate':
        frames[2].stamp_ns = frames[1].stamp_ns
    elif invalid == 'reversed':
        frames.reverse()
    elif invalid == 'empty_scan':
        frames[2].points_um = np.empty((0, 3), np.int32)
        frames[2].structure_terminal = np.empty(0, np.uint8)
    elif invalid == 'labels':
        frames[2].structure_terminal[1] = 2
    elif invalid == 'float':
        frames[2].points_um = frames[2].points_um.astype(float)
    elif invalid == 'identity':
        context = replace(context, scene_revision='b' * 64)
    elif invalid == 'config':
        context = replace(context, config_digest='0' * 64)
    elif invalid == 'no_return':
        frames[2].points_um[:] = 0
    elif invalid == 'no_keys':
        frames[2].origin_container = (1., 1., 1.)
    out = tmp_path / invalid
    with pytest.raises(ValueError, match=error):
        next(capture(context, frames, out))
    result = json.loads((out / 'result.json').read_bytes())
    assert not result['passed'] and result['completed'] == 0
    if invalid in ('no_return', 'no_keys'):
        receipt = yaml.safe_load((out / '2/receipt.yaml').read_bytes())
        assert receipt['hit_keys'] == receipt['free_keys'] == 0
        assert (out / '2/rays.bin').is_file()


def test_forged_snapshot_receipt_cannot_advance_planning(context, frames, tmp_path, monkeypatch):
    out = tmp_path / 'forged'
    run = subprocess.run

    def alter_last_snapshot(*args, **kwargs):
        process = run(*args, **kwargs)
        path = out / '2/receipt.yaml'
        receipt = yaml.safe_load(path.read_bytes())
        receipt['snapshot']['observed_revision'] = 2
        path.write_text(yaml.safe_dump(receipt))
        return process

    monkeypatch.setattr(subprocess, 'run', alter_last_snapshot)
    with pytest.raises(ValueError, match='N4_OBSERVER_UPDATE_MISMATCH at 2'):
        next(capture(context, frames, out))
    result = json.loads((out / 'result.json').read_bytes())
    assert not result['passed'] and result['completed'] == 0
    assert (out / '2/voxels.bin').is_file()


def test_native_capture_retains_repeatable_owner_grids(context, frames, tmp_path):
    cfg = ObserverConfiguration.load(context.geometry, context.config)
    first, reset = tmp_path / 'first', tmp_path / 'reset'
    identities = capture_native(context, frames, first)
    assert [row['observed_revision'] for row in identities] == [1, 2, 3]
    assert capture_native(context, frames, reset) == identities
    for i, identity in enumerate(identities):
        step = first / str(i)
        assert identity == yaml.safe_load((step / 'receipt.yaml').read_bytes())['snapshot']
        assert (step / 'voxels.bin').stat().st_size == 2 * np.prod(cfg.dimensions_xyz)
        assert len((step / 'columns.tsv').read_text().splitlines()) == np.prod(cfg.dimensions_xyz[:2])
        for filename in ('voxels.bin', 'columns.tsv'):
            assert (step / filename).read_bytes() == (reset / str(i) / filename).read_bytes()
    result = json.loads((first / 'result.json').read_bytes())
    assert result['passed'] and result['stage'] == 'native' and result['completed'] == 3
