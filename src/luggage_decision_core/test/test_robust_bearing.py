"""Only a well supported, signed sensor slope can identify a placed end."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from luggage_decision_tools.input_geometry import placed_directions


@pytest.fixture
def box():
    x, y = np.indices((25, 20))
    surface = dict(resolution_m=.02, origin_xy_container=(-.25, -.2),
                   state=np.full(x.shape, 'occupied'), confidence=np.full(x.shape, 'sensor'))
    geometry = NS(object_id='box', nominal_dimensions_wdh=(.50, .40, .25))
    record = NS(geometry=geometry, nominal_translation=(0., 0., .655),
                nominal_quaternion_xyzw=(0., 0., 0., 1.))
    return [record], surface, (x-12)*.02, (y-9.5)*.02


def layer(heights_container):
    return dict(mean_z_container=heights_container.ravel(order='F').tolist(),
                support_valid=[True]*heights_container.size, var_z_m2=[0.]*heights_container.size)


@pytest.mark.parametrize('sign', [1., -1.])
def test_bevel_does_not_change_either_measured_end(box, sign):
    records, surface, x, y = box
    measured_top_z_container = .78 - sign*.007*x - .020*(y < -.16)
    metadata = dict(measured_top_z_container=measured_top_z_container)
    result = placed_directions(records, surface, metadata, .6)
    assert result['box']['yaw_rad'] == pytest.approx(0. if sign > 0 else math.pi)
    assert result == placed_directions(records, surface, metadata, .6)
    # Invert the symmetry axis without changing the physical downhill end.
    records[0].nominal_quaternion_xyzw = (0., 0., 1., 0.)
    assert placed_directions(records, surface, metadata, .6)['box']['yaw_rad'] == pytest.approx(
        result['box']['yaw_rad'])


def test_x_fastest_stats_take_precedence_and_never_restore_stale_columns(box):
    records, surface, x, y = box
    stats = layer(.78 - .007*x)
    metadata = dict(measured_top_z_container=.78 + .007*x, elevation_stats_v1=stats)
    assert placed_directions(records, surface, metadata, .6)['box']['yaw_rad'] == pytest.approx(0.)
    stats['support_valid'] = (y > 0.).ravel(order='F').tolist()
    assert not placed_directions(records, surface, metadata, .6)
    stats['support_valid'] = [1]*x.size
    assert not placed_directions(records, surface, metadata, .6)
    stats['support_valid'] = [True]*(x.size-1)
    assert not placed_directions(records, surface, metadata, .6)


@pytest.mark.parametrize('fault', ['flat', 'subfloor', 'tilt', 'diagonal', 'reversed', 'ridge',
                                   'ambiguous', 'rough', 'variance', 'square', 'model'])
def test_indeterminate_or_untrusted_tops_do_not_supply_directions(box, fault):
    records, surface, x, y = box
    # Opposing slopes can pass the global slope and alignment gates.
    slopes = dict(flat=0*x, subfloor=.004*x, tilt=.019*x, diagonal=.009*x+.009*y,
                  reversed=np.where(y > 0, -.014*x, .002*x),
                  ridge=np.where(x < 0, -.016*x, .004*x),
                  ambiguous=.012*np.abs(x), rough=.007*x + .013*np.sign(np.sin(x*120 + y*46)))
    stats = layer(.78 + slopes.get(fault, .007*x))
    if fault == 'variance':
        stats['var_z_m2'] = [.01**2]*x.size
    if fault == 'square':
        records[0].geometry.nominal_dimensions_wdh = (.43, .4, .25)
    if fault == 'model':
        surface['confidence'][:] = 'model'
    metadata = dict(elevation_stats_v1=stats, measured_top_z_container=.78+.007*x)
    assert placed_directions(records, surface, metadata, .60) == {}


def test_post_trim_coverage_counts_blind_footprint_even_with_good_sample_ratio(box):
    records, surface, x, y = box
    # 80% measured, 70% of those lie on a clean plane. Only 56% of the
    # physical footprint survives. Dropping the missing cells would admit it.
    heights_container = np.where(x < .15, .78 - .007*x - .018*(x < -.13), np.nan)
    assert np.isfinite(heights_container).sum() == 400
    assert not placed_directions(records, surface, dict(measured_top_z_container=heights_container), .6)


def test_bearing_uses_variance_of_each_column_mean(box):
    from luggage_perception.dynamic_top_surface import measured_top_samples
    records, surface, x, _ = box
    stats = layer(.78 - .007*x)
    stats.update(var_z_m2=[.010**2]*x.size, scan_count=[1]*x.size)
    metadata = dict(elevation_stats_v1=stats)
    assert not placed_directions(records, surface, metadata, .6)
    stats['scan_count'] = np.where(x < 0, 64, 100).ravel(order='F').tolist()
    points, variances = measured_top_samples(surface, metadata)
    np.testing.assert_allclose(variances, .010**2 / np.where(points[:, 0] < -1e-9, 64, 100))
    assert placed_directions(records, surface, metadata, .6)['box']['yaw_rad'] == pytest.approx(0.)


def test_prepare_margin_and_execute_remeasure_each_lease(box):
    records, surface, x, _ = box
    metadata = dict(elevation_stats_v1=layer(.78 - .00539*x))
    args = records, surface, metadata, .6
    assert not placed_directions(*args, bearing_policy='prepare')
    assert placed_directions(*args, bearing_policy='execute')['box']['yaw_rad'] == 0.
    metadata['elevation_stats_v1'] = layer(.78 - .0049966*x)
    assert not placed_directions(*args)
    metadata['elevation_stats_v1'] = layer(.78 + .006*x)
    assert placed_directions(*args, bearing_policy='prepare')['box']['yaw_rad'] == math.pi
    with pytest.raises(ValueError):
        placed_directions(*args, bearing_policy='unknown')
