"""Frame identity, ambiguity and invalidation at the installed interface."""
import numpy as np
import pytest

from luggage_mapping.lidar_surface import Surface


def surface(**kwargs):
    return Surface(1.47, source='livox', clock='ros', generation='A', **kwargs)


def add(layer, stamp, n=1, z=.65, transform=np.eye(4), generation='A'):
    return layer.update(np.tile([0, 0, z], (n, 1)), stamp, transform, generation)


def test_count_frames_and_ignore_full_replay():
    layer = surface()
    stamps = (1797328225623181075, 1797328225623181076)
    for used in [1, 0]:
        assert add(layer, stamps[1], 2) == 2*used
        assert add(layer, stamps[0]) == used
    xyz = layer.snapshot()[:, 98, 74]
    np.testing.assert_allclose(xyz[:3], [0, 0, .65])
    assert xyz[4] == xyz[5] == 3
    evidence = layer.evidence()
    assert evidence['frame_count'][98, 74] == 2
    assert evidence['first_ns'][98, 74] == stamps[0]
    assert evidence['last_ns'][98, 74] == stamps[1]


def test_rejected_frames_cannot_form_surface():
    layer = surface()
    add(layer, 1, 30)
    assert add(layer, 1, 30) == 0
    with pytest.raises(ValueError, match='duplicate'):
        add(layer, 1, 30, .75)
    with pytest.raises(ValueError, match='TF'):
        add(layer, 2, transform=None)
    assert np.isnan(layer.snapshot()[2]).all()


def test_competing_peaks():
    layer = surface()
    for stamp in range(1, 5):
        add(layer, stamp, 2, .65 if stamp < 3 else .75)
    assert layer.snapshot()[6, 98, 74] == 1
    assert layer.evidence()['frame_count'][98, 74] == 2


@pytest.mark.parametrize('reason', ['generation', 'removal', 'reset', 'disabled'])
def test_invalidated(reason):
    layer = surface(enabled=reason != 'disabled')
    if reason != 'disabled':
        add(layer, 1, 2)
        add(layer, 2)
        assert np.isfinite(layer.snapshot()[2]).any()
        if reason == 'generation':
            assert add(layer, 3, generation='B') == 0
        else:
            layer.invalidate(reason)
    assert add(layer, 4) == 0
    with pytest.raises(ValueError, match=reason):
        layer.snapshot()
    with pytest.raises(ValueError, match=reason):
        layer.evidence()


def test_peak_replacement_counts_frames_once_across_bins():
    layer = surface()
    for stamp in (1, 2):
        add(layer, stamp, 2)
    assert layer.evidence()['first_ns'][98, 74] == 1
    for stamp in (3, 4, 5):
        layer.update([[0, 0, .755], [0, 0, .765]], stamp, np.eye(4), 'A')
    evidence = layer.evidence()
    assert evidence['frame_count'][98, 74] == 3
    assert evidence['first_ns'][98, 74] == 3
    assert evidence['last_ns'][98, 74] == 5
    assert np.isclose(layer.snapshot()[2, 98, 74], .76)


@pytest.mark.parametrize('read_early', [True, False])
def test_single_frame_peak_cannot_inherit_previous_evidence(read_early):
    layer = surface()
    add(layer, 1, 2)
    add(layer, 2, 2)
    if read_early:
        assert layer.evidence()['frame_count'][98, 74] == 2
    add(layer, 3, 5, .75)
    assert np.isnan(layer.snapshot()[2, 98, 74])
    missing = layer.evidence()
    for field in ('frame_count', 'first_ns', 'last_ns'):
        assert missing[field][98, 74] == 0
    add(layer, 4, 2, .75)
    assert np.isclose(layer.snapshot()[2, 98, 74], .75)
    fresh = layer.evidence()
    assert fresh['frame_count'][98, 74] == 2
    assert fresh['first_ns'][98, 74] == 3
    assert fresh['last_ns'][98, 74] == 4
