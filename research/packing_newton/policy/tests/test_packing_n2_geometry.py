"""Run against the isolated wheel on a CUDA device."""
import json

import numpy as np
import pytest

from packing_newton.policy.contract import digest, read_manifest, specification
from packing_newton.policy.geometry import cpu, Device
from packing_newton.policy.verify import differences


def sample():
    states = np.ones((3, 2, 4, 6), dtype=np.uint8)
    active = np.ones_like(states)
    states[0, 1, 2, 2] = 2
    states[0, 1, 2, 3] = 0
    active[1, 1, 2, 2] = 0
    states[2, 1, 2, 3] = 99
    bounds = np.array([[2, 2, 1, 3, 3, 2], [3, 2, 1, 4, 3, 2], [2, 2, 1, 4, 3, 2],
                       [2, 2, 0, 4, 3, 1], [-1, 0, 0, 1, 1, 1], [0, 0, 0, 7, 4, 2],
                       [0, 0, 0, 0, 4, 2]], dtype=np.int32)
    return states, active, np.stack([bounds]*len(states))


def test_known_free_unknown_precedence_inactive_and_unverified():
    inputs = sample()
    expected = np.array([[2, 1, 1, 0, 3, 3, 3], [1, 0, 1, 0, 3, 3, 3],
                         [0, 1, 1, 0, 3, 3, 3]], dtype=np.int32)
    np.testing.assert_array_equal(cpu(*inputs), expected)
    device = Device(*inputs)
    for indices in ([0, 1, 2], [2], [1, 2, 1]):
        np.testing.assert_array_equal(device.evaluate(np.asarray(indices, np.int32)), expected[indices])
    for invalid in ([-1], [3], []):
        with pytest.raises(ValueError, match='WORLD_INDICES'):
            device.evaluate(np.array(invalid, np.int32))


def test_malformed_shapes_and_no_fallback():
    states, active, bounds = sample()
    for method in (cpu, Device):
        with pytest.raises(ValueError, match='INVALID_NOMINAL'):
            method(states, active[:, :, 1:], bounds)
        with pytest.raises(ValueError, match='INVALID_NOMINAL'):
            method(states, active, bounds.astype(np.int64))
    with pytest.raises(ValueError, match='CUDA_REQUIRED'):
        Device(states, active, bounds, device='cpu')


def test_differential_reports_first_slot_in_original_group_order():
    expected = np.zeros((6, 4), np.int32)
    bad = expected.copy()
    bad[3, 2] = 2
    bad[5, 1] = 3
    report = differences(bad, expected, ('legacy', 'priority'))
    assert report['legacy']['differences'] == 0
    assert report['priority'] == dict(differences=2, first_difference=dict(
        group=3, candidate_id='c2', actual=2, expected=0))


def test_input_hashes_bind_both_observations_and_detached_reference(tmp_path):
    names = ('geometry.npz', 'expected.npy', 'decisions.json.gz', 'tune.npz', 'tune_expected.npy')
    for name in names:
        (tmp_path / name).write_bytes(name.encode())
    manifest = tmp_path / 'input.json'
    manifest.write_text(json.dumps(dict(spec=specification(),
        sha256={name: digest(tmp_path / name) for name in names})))
    assert read_manifest(manifest) == specification()
    for name in names:
        (tmp_path / name).write_bytes(b'wrong')
        with pytest.raises(ValueError, match='INPUT_MISMATCH'):
            read_manifest(manifest)
        (tmp_path / name).write_bytes(name.encode())
