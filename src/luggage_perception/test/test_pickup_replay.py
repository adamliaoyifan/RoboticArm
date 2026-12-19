import numpy as np
import pytest

from luggage_perception.eval.pickup_samples import read_capture, sha, spread


def test_pinned_arrays_and_one_byte_change(tmp_path):
    source = tmp_path / 'input.npz'
    np.savez(source, depth=np.ones((3, 4), np.uint16), K=np.eye(3).ravel(),
             mask=np.ones((3, 4), bool), mat=np.eye(4))
    digest = sha(source)
    row = read_capture(source, 1797334090994847009, digest)
    assert row.stamp_ns == 1797334090994847009
    assert not row.depth.flags.writeable
    source.write_bytes(source.read_bytes()+b'x')
    with pytest.raises(ValueError, match='digest'):
        read_capture(source, row.stamp_ns, digest)


def test_all_pairs_distinct_stamps_and_limits():
    data = [dict(stamp_ns=i, pick_pose=dict(position_m=[x, 0., z])) for i,(x,z) in
            enumerate([(0., 0.), (.05, .02), (.01, .003), (.002, .01), (.01, .002)])]
    limits = dict(max_pairwise_xy_mm=50, max_pairwise_z_mm=20)
    assert spread(data, 'pick_pose', limits) == dict(pairs=10, max_xy_mm=50, max_z_mm=20)
    for kw in (dict(max_pairwise_xy_mm=49), dict(max_pairwise_z_mm=19)):
        with pytest.raises(ValueError):
            spread(data, 'pick_pose', limits | kw)
    with pytest.raises(ValueError):
        spread(data[:-1]+data[:1], 'pick_pose', limits)
