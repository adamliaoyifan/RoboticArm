"""Flat operation settings remain valid without ROS or a running map."""
import pytest

from luggage_description.operation_defaults import operation_elevation_stats, resolve_operation


def test_default_support_keeps_legacy_observers_and_grid_g():
    for backend in ('observer', 'grid_g'):
        config = resolve_operation('/share', {'occupancy_backend': backend}, {})
        assert config['operation_elevation_stats_enabled'] == 'false'
        assert operation_elevation_stats(config) is None
        assert config['operation_support_policy'] == 'native_horizontal_contact_v1'
        assert config['operation_support_thresholds_json'] == ''
    with pytest.raises(ValueError, match='ELEVATION_STATS_REQUIRES_OBSERVER'):
        resolve_operation('/share', {'occupancy_backend': 'grid_g'}, {'operation_elevation_stats_enabled': True})


def test_explicit_observer_stats_can_be_enabled_independently():
    config = resolve_operation('/share', {'operation_elevation_stats_enabled': True},
                               {'operation_elevation_consistency_band_m': 0,
                                'operation_elevation_max_age_ms': 2**32-1})
    assert operation_elevation_stats(config) == dict(enabled=True, history_scans=16, step_reset_m=.05,
                                                     max_age_ms=2**32-1, consistency_band_m=0.)
    assert config['operation_support_policy'] == 'native_horizontal_contact_v1'


@pytest.mark.parametrize('field,values', [
    ('stats_enabled', [0, 'yes', [True]]),
    ('history_scans', [0, -1, 2**32, 1.5, True, [1]]),
    ('max_age_ms', [0, -1, 2**32, '1.0', True]),
    ('step_reset_m', [0, -.01, 'inf', 'nan', False]),
    ('consistency_band_m', [-.01, 'inf', 'nan', True]),
])
def test_disabled_elevation_still_validates_profile_and_cli(field, values):
    for value in values:
        override = {'operation_elevation_' + field: value}
        with pytest.raises(ValueError):
            resolve_operation('/share', override, {})
        with pytest.raises(ValueError):
            resolve_operation('/share', {}, override)
