"""Independent source/time/frame boundary controls; synthetic survey records."""
from dataclasses import replace

import pytest

from luggage_mapping.verified_empty import VerifiedEmptyRegion


@pytest.fixture
def record():
    return VerifiedEmptyRegion('survey', 'container', 'a'*64, 'b'*64, 'scene', 'c'*64,
        'd'*64, 'fixture-surveyor', 'survey', 'ros', 100, 200, (-.5,-.5,.53), (.5,.5,1.53), .01)


def test_record_round_trip_retains_absolute_coordinates_and_independent_source(record):
    restored = VerifiedEmptyRegion.from_record(record.record())
    assert restored == record
    assert restored.begin_container[2] == .53
    restored.admit_session(scene_revision='scene', geometry_hash='a'*64, now_ns=150)


@pytest.mark.parametrize('change', [dict(source_kind='operator_only'), dict(uncertainty_m=float('nan')),
    dict(begin_container=[0,0,float('inf')]), dict(uncertainty_m=.5), dict(source_sha256=''),
    dict(acquired_stamp_ns=True), dict(expires_stamp_ns=100), dict(clock_domain='wall')])
def test_invalid_evidence_refused(record, change):
    with pytest.raises(ValueError): replace(record, **change)


@pytest.mark.parametrize('change', [dict(schema='other'), dict(frame_id='world'),
    dict(length_unit='cm'), dict(unknown_option=True)])
def test_wrong_schema_or_unknown_option_refused(record, change):
    value = record.record()
    value.update(change)
    with pytest.raises(ValueError, match='VERIFICATION_SCHEMA_MISMATCH'):
        VerifiedEmptyRegion.from_record(value)


@pytest.mark.parametrize('now', [99, 200, 201])
def test_future_or_expired_record_refused(record, now):
    with pytest.raises(ValueError, match='VERIFICATION_NOT_CURRENT'):
        record.admit_session(scene_revision='scene', geometry_hash='a'*64, now_ns=now)


def test_wrong_scene_refused(record):
    with pytest.raises(ValueError, match='VERIFICATION_SESSION_MISMATCH'):
        record.admit_session(scene_revision='another-scene', geometry_hash='a'*64, now_ns=150)
