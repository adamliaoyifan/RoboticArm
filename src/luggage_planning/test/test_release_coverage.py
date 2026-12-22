"""Measured coverage remains strict; FOV ranking never inserts observations."""
from copy import deepcopy
from types import SimpleNamespace
import numpy as np
import pytest
from luggage_planning.joint_operation.release_coverage import release_coverage,projected_missing_columns
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.geometry.interior_view_scorer import CameraIntrinsics


def surface():
    return dict(resolution_m=.02,origin_xy_container=(-.02,-.02),
        state=[['occupied']*2 for _ in range(2)],surface_z_container=[[.65]*2 for _ in range(2)])


@pytest.mark.parametrize('damage',(None,'unknown','free','wrong_height','empty'))
def test_all_observed_top_columns_required_and_missing_points_are_measured(damage):
    s=surface();target=Transform((0.,0.,.60),(0.,0.,0.,1.));dimensions=(.04,.04,.10)
    if damage in ('unknown','free'):s['state'][1][1]=damage;s['surface_z_container'][1][1]=None
    if damage=='wrong_height':s['surface_z_container'][1][1]=.70
    if damage=='empty':target=Transform((1.,0.,.60),(0.,0.,0.,1.))
    before=deepcopy(s);result=release_coverage(s,target,dimensions)
    assert result['accepted']==(damage is None)
    assert result['expected_columns']==(0 if damage=='empty' else 4)
    assert len(result['missing_points_container'])==(0 if damage in (None,'empty') else 1)
    assert s==before


def test_projected_cell_count_uses_calibrated_forward_camera_axes():
    identity=Transform((0.,0.,0.),(0.,0.,0.,1.));k=CameraIntrinsics(100,100,100,100,50,50)
    points=[(0.,0.,1.),(.49,0.,1.),(.51,0.,1.),(0.,0.,-1.)]
    assert projected_missing_columns(points,identity,identity,k)==2
    down=Transform((0.,0.,2.),(1.,0.,0.,0.))
    assert projected_missing_columns(points[:1],identity,down,k)==1


def test_view_orientation_aims_missing_footprint_centre_in_camera_fov():
    from luggage_planning.joint_operation.release_coverage import camera_aimed_at_missing
    container=Transform((1.,2.,0.),(0.,0.,0.,1.))
    points=[(-.1,-.1,.6),(.1,.1,.6)]
    camera=camera_aimed_at_missing((0.,0.,1.2),points,container)
    assert projected_missing_columns(points,container,camera,CameraIntrinsics(100,100,50,50))==2


def test_explicit_observation_fraction_never_fills_missing_or_proves_stack():
    target=Transform((0.,0.,.60),(0.,0.,0.,1.));dimensions=(.04,.04,.10)
    s=surface();s['state'][1][1]='unknown';s['surface_z_container'][1][1]=None
    before=deepcopy(s)
    assert release_coverage(s,target,dimensions,min_observed_ratio=.6)['accepted']
    assert not release_coverage(s,target,dimensions)['accepted']
    s['state'][1][0]='free';s['surface_z_container'][1][0]=None
    assert not release_coverage(s,target,dimensions,min_observed_ratio=.6)['accepted']
    assert before['state'][1][1]=='unknown'
    assert release_coverage(before,target,dimensions,min_observed_ratio=.6)['missing_points_container']


@pytest.mark.parametrize('ratio',(0.,-1.,1.01,float('nan')))
def test_invalid_observation_fraction_is_not_accepted(ratio):
    with pytest.raises(ValueError,match='RELEASE_OBSERVATION_RATIO_REQUIRED'):
        release_coverage(surface(),Transform((0.,0.,.6),(0.,0.,0.,1.)),(.04,.04,.1),min_observed_ratio=ratio)


@pytest.mark.parametrize('angle', (0., 2.3684728468585832e-8, .05, .1-1e-8))
def test_release_top_tilt_below_user_limit_is_admitted(angle):
    from scipy.spatial.transform import Rotation
    target = Transform((0., 0., .6), tuple(Rotation.from_euler('x', angle).as_quat()))
    result = release_coverage(surface(), target, (.04, .04, .1))
    assert result['accepted']
    assert result['top_tilt_rad'] == pytest.approx(angle)


@pytest.mark.parametrize('angle', (.1, .1+1e-8, .2, np.pi))
def test_release_top_at_or_above_limit_is_refused(angle):
    from scipy.spatial.transform import Rotation
    target = Transform((0., 0., .6), tuple(Rotation.from_euler('x', angle).as_quat()))
    with pytest.raises(ValueError, match='OBSERVED_RELEASE_TARGET_MUST_BE_UPRIGHT'):
        release_coverage(surface(), target, (.04, .04, .1))


def test_tilt_uses_rotated_top_plane_without_mutating_pose_or_sensor_map():
    from scipy.spatial.transform import Rotation
    angle = .09
    target = Transform((0., 0., .6), tuple(Rotation.from_euler('x', angle).as_quat()))
    # Independent analytic top plane: z = centre_z + h/(2*cos(a)) + y*tan(a).
    ys = -.4 + (np.arange(40)+.5)*.02
    heights = .6 + .1/(2*np.cos(angle)) + ys*np.tan(angle)
    s = dict(resolution_m=.02, origin_xy_container=(-.01, -.4),
             state=[['occupied']*40], surface_z_container=[heights.tolist()])
    before = deepcopy(s)
    result = release_coverage(s, target, (.1, 1., .1))
    assert result['accepted'] and result['matched_columns'] == 40
    assert s == before
    s['surface_z_container'] = [[.65]*40]
    assert not release_coverage(s, target, (.1, 1., .1))['accepted']


def test_measured_height_rescues_one_voxel_high_voxel_top():
    # Reconstructed from archived s1 box 7 (closed5-aPbDSA heights.json):
    # expected top 1.277125 m, occupied voxel upper 1.290 m (one voxel above
    # the true surface at .01 m resolution), measured endpoints ~1.271449 m.
    target=Transform((0.,0.,1.277125-.05),(0.,0.,0.,1.));dimensions=(.04,.04,.10)
    s=dict(resolution_m=.01,origin_xy_container=(-.02,-.02),
        state=[['occupied']*2 for _ in range(2)],
        surface_z_container=[[1.290]*2 for _ in range(2)])
    baseline=release_coverage(s,target,dimensions)
    assert not baseline['accepted']
    measured=[[1.271449]*2 for _ in range(2)]
    rescued=release_coverage(s,target,dimensions,measured_top=measured)
    assert rescued['accepted'] and rescued['matched_columns']==4


@pytest.mark.parametrize('state',('free','unknown'))
def test_measured_height_never_grants_contact_without_top_voxel(state):
    target=Transform((0.,0.,.55),(0.,0.,0.,1.));dimensions=(.04,.04,.10)
    s=dict(resolution_m=.02,origin_xy_container=(-.02,-.02),
        state=[['occupied','occupied'],['occupied',state]],
        surface_z_container=[[.60,.60],[.60,None]])
    measured=[[.60,.60],[.60,.60]]
    result=release_coverage(s,target,dimensions,measured_top=measured)
    assert not result['accepted'] and result['matched_columns']==3
    # The measured height never drags the ratio over the missing column:
    # three occupied columns match, the measured one without a top voxel does not.
    assert release_coverage(s,target,dimensions,min_observed_ratio=.75,measured_top=measured)['accepted']


def test_present_measured_height_decides_absent_falls_back_to_voxel():
    target=Transform((0.,0.,.55),(0.,0.,0.,1.));dimensions=(.04,.04,.10)
    s=dict(resolution_m=.02,origin_xy_container=(-.02,-.02),
        state=[['occupied']*2 for _ in range(2)],surface_z_container=[[.60]*2 for _ in range(2)])
    # Voxel top agrees; a present measured height outside tolerance overrules
    # it (a low surface must not be passed by a stale voxel top).
    assert release_coverage(s,target,dimensions)['accepted']
    low=[[.55,.55],[.55,.55]]
    assert not release_coverage(s,target,dimensions,measured_top=low)['accepted']
    assert not release_coverage(s,target,dimensions,measured_top=[[.55,.55],[.55,None]])['accepted']
    # Absent everywhere falls back to the voxel comparison exactly.
    absent=[[None,None],[None,None]]
    fallback=release_coverage(s,target,dimensions,measured_top=absent)
    assert fallback['accepted']==release_coverage(s,target,dimensions)['accepted']
    # A measured height only rescues its own column, not its neighbours'.
    mixed=[[.60,.60],[.55,.60]]
    assert release_coverage(s,target,dimensions,measured_top=mixed)['matched_columns']==3


def test_absent_measured_grid_matches_voxel_baseline_and_shape_is_checked():
    target=Transform((0.,0.,.55),(0.,0.,0.,1.));dimensions=(.04,.04,.10)
    s=dict(resolution_m=.02,origin_xy_container=(-.02,-.02),
        state=[['occupied']*2 for _ in range(2)],surface_z_container=[[.60]*2 for _ in range(2)])
    absent=[[None,None],[None,None]]
    with_absent=release_coverage(s,target,dimensions,measured_top=absent)
    baseline=release_coverage(s,target,dimensions)
    assert with_absent['accepted']==baseline['accepted']
    assert with_absent['matched_columns']==baseline['matched_columns']
    with pytest.raises(ValueError,match='MEASURED_TOP_GRID_SHAPE_MISMATCH'):
        release_coverage(s,target,dimensions,measured_top=[[.6]*2])


def test_elevation_columns_are_x_fastest_and_invalid_support_has_no_fallback():
    target = Transform((0., 0., .60), (0., 0., 0., 1.))
    grid = surface()
    dimensions = (.04, .04, .10)
    baseline = release_coverage(grid, target, dimensions)
    assert baseline == release_coverage(grid, target, dimensions, elevation_stats=None)
    stats = dict(mean_z_container=[.65, .65, .65, .65], support_valid=[True]*4)
    assert release_coverage(grid, target, dimensions, measured_top=[[.55]*2]*2,
                            elevation_stats=stats)['accepted']
    stats['support_valid'][1] = False
    stats['mean_z_container'][3] = .60
    result = release_coverage(grid, target, dimensions, measured_top=[[.65]*2]*2,
                              elevation_stats=stats)
    assert not result['accepted'] and result['matched_columns'] == 2
    np.testing.assert_allclose(result['missing_points_container'],
                               [[.01, -.01, .65], [.01, .01, .65]])
    grid['state'][0][0] = 'unknown'
    assert release_coverage(grid, target, dimensions, elevation_stats=stats)['matched_columns'] == 1


def shifted_coverage(heights, stamps, **kwargs):
    s = surface()
    s['confidence'] = [['sensor']*2]*2
    layer = dict(support_valid=[True]*4, valid=[True]*4, last_stamp_ns=stamps,
                 mean_z_container=heights)
    return release_coverage(s, Transform((0., 0., 1.175), (0., 0., 0., 1.)), (.04, .04, .25),
        predicted_settlement_interval_m=(.024, .029), elevation_stats=layer, release_stamp_ns=10, **kwargs)


def test_layer_three_midpoint_phantom_and_per_column_acquisition():
    good = shifted_coverage([1.2535, 1.2935]*2, [11]*4)
    assert good['accepted'] and good['midpoint_top_z_container'] == pytest.approx(1.2735)
    assert good['expected_top_z_container'] == pytest.approx(1.3)
    assert not shifted_coverage([1.295]*4, [11]*4)['accepted']
    mixed = shifted_coverage([1.27]*4, [11, 10, 11, 9])
    assert mixed['matched_columns'] == 2 and not mixed['accepted']
    assert np.asarray(mixed['missing_points_container'])[:, 0] == pytest.approx([.01, .01])


def test_shifted_measurement_cannot_use_voxel_or_legacy_fallback():
    with pytest.raises(ValueError, match='POST_RELEASE_ELEVATION_REQUIRED'):
        release_coverage(surface(), Transform((0., 0., .6), (0., 0., 0., 1.)), (.04, .04, .1),
            predicted_settlement_interval_m=(.01, .02), measured_top=[[.635]*2]*2)


@pytest.mark.parametrize('bad', [(), (.01,), (-.01, .01), (.02, .01), (0., .03001),
                                 (False, .01), ('0', .01), (float('nan'), .01), (0., np.inf)])
def test_malformed_prediction_fails_closed(bad):
    with pytest.raises(ValueError, match='INVALID_PREDICTED_SETTLEMENT_INTERVAL'):
        release_coverage(surface(), Transform((0., 0., .6), (0., 0., 0., 1.)), (.04, .04, .1),
                         predicted_settlement_interval_m=bad)


def test_shift_after_tilt_preserves_footprint_and_scanner_clearance():
    from scipy.spatial.transform import Rotation
    from luggage_planning.joint_operation.post_place_explore import _scanner_clearance_z_container
    target = Transform((0., 0., .6), tuple(Rotation.from_euler('x', .09).as_quat()))
    s = surface()
    s.update(state=[['unknown']*2]*2, confidence=[['sensor']*2]*2)
    nominal = release_coverage(s, target, (.04, .032, .1))
    shifted = release_coverage(s, target, (.04, .032, .1), predicted_settlement_interval_m=(.024, .029),
        elevation_stats=dict(support_valid=[True]*4, valid=[True]*4, last_stamp_ns=[11]*4,
                             mean_z_container=[.625]*4), release_stamp_ns=10)
    missing = shifted['missing_points_container']
    points = np.array(nominal['missing_points_container'])
    assert len(points) > 0 and np.asarray(missing) == pytest.approx(points-[0., 0., .0265])
    ports = SimpleNamespace(last_release_coverage=shifted)
    assert _scanner_clearance_z_container(ports, missing) == max(points[:, 2])
