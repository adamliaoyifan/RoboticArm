import pytest

from newton_v1_check import verify_inset, verify_settling
from verify_live_decision import audit


def test_inset_requires_frozen_request_and_xy_gap_on_every_side():
    geometry = dict(hull=dict(lower=[-.745, -.985, .53], upper=[.745, .985, 2.117]),
                    hull_margin_m=.02, eval_placement_inset_m=.05)
    placement = dict(lower=[-.675, .035, .53], upper=[-.125, .435, .78])
    assert verify_inset(geometry, placement, .05) == pytest.approx(.07)
    with pytest.raises(ValueError, match='PLACEMENT_INSET'):
        verify_inset(geometry, placement, .04)
    for change in [dict(lower=[-.725, .035, .53]), dict(upper=[-.125, .935, .78])]:
        with pytest.raises(ValueError, match='PLACEMENT_INSET'):
            verify_inset(geometry, placement | change, .05)
    with pytest.raises(ValueError, match='FLOOR_REQUIRED'):
        verify_inset(geometry, placement | dict(lower=[-.675, .035, .55]), .05)


def test_observed_settling_requires_floor_load_and_stable_pose():
    poses = [[.1, .2, .655, 0., 0., 0., 1.]] * 1000
    loads = [78.4] * len(poses)
    assert verify_settling(poses, loads, .01)['post_release_s'] == 10.
    with pytest.raises(ValueError, match='SHORT_SETTLING_TRACE'):
        verify_settling(poses[:500], loads[:500], .01)
    with pytest.raises(ValueError, match='UNSTABLE_RELEASE'):
        verify_settling(poses, [0.] * len(poses), .01)
    poses[-1] = [.15, .2, .655, 0., 0., 0., 1.]
    with pytest.raises(ValueError, match='UNSTABLE_RELEASE'):
        verify_settling(poses, loads, .01)


def test_evaluation_rejects_measured_run(tmp_path):
    (tmp_path/'manifest.json').write_text('{"engine":"newton","size_source":"measured"}')
    with pytest.raises(ValueError, match='NEWTON_EVAL_SIZE'):
        audit(tmp_path, newton_eval_assets=tmp_path)
