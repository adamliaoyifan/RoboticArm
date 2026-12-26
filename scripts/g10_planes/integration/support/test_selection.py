"""Actual D2 directed selection, upright ranking and same-source XYZ admission."""
import csv
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from luggage_msgs.msg import SurfaceContractV2

from luggage_mapping.observer import assemble_snapshot
from luggage_planning.placement_prior.requests import enumerate_placements
from g10_planes.integration.support.held_scene import known_geometry
from g10_planes.integration.support.selection import empty_config, empty_map, select


def _cases():
    with Path(__file__).with_name('CASES.csv').open() as stream:
        for row in csv.DictReader(stream):
            yield pytest.param(tuple(int(row[key]) / 1000 for key in
                ('width_mm', 'depth_mm', 'height_mm')), id=row['id'])


@pytest.fixture(scope='module')
def controlled():
    return empty_map(inner=(1.2, 1.2, 1.58))


def test_declaration_has_no_sensor_history(controlled):
    assert controlled.volume.origin_container == (-.6, -.6, 0.)
    assert controlled.volume.dimensions_xyz == (60, 60, 79)
    assert controlled.source.observed_revision == controlled.source.last_integrated_stamp_ns == 0
    assert set(controlled.volume.evidence_sources) == {2}
    assert {v for row in controlled.surface.record()['confidence'] for v in row} == {'initial_empty'}
    restored = empty_map(inner=(1.2, 1.2, 1.58))
    assert controlled.source == restored.source and controlled.volume == restored.volume
    assert controlled.surface.identity == restored.surface.identity
    # Fast DDS leaves CDR alignment bytes unspecified. Compare every decoded field.
    first, second = [message_to_ordereddict(deserialize_message(m.surface.surface_cdr, SurfaceContractV2))
                     for m in (controlled, restored)]
    assert first == second


@pytest.mark.parametrize('wdh', tuple(_cases()))
def test_each_direction_and_upright_control(controlled, wdh):
    geometry = known_geometry(wdh)
    for pose, yaws in [('WDH', (0, 180)), ('DWH', (90, 270)),
                       ('WHD', (0, 180)), ('HWD', (90, 270)), ('auto', (None,))]:
        for yaw in yaws:
            report = {}
            targets = select(controlled, wdh, pose_id=pose, yaw_deg=yaw,
                             geometry=geometry, diagnostics=report)
            assert len(set(targets)) == len(targets) == len(report['checks']) == 8, (pose, yaw, report)
            assert min(np.linalg.norm(t.translation[:2]) for t in targets) <= .02
            for target, verdict in zip(targets, report['checks']):
                rotation = Rotation.from_quat(target.quaternion_xyzw).as_matrix()
                if yaw is None:
                    np.testing.assert_allclose(rotation[:, 2], (0, 0, 1), atol=1e-12)
                else:
                    roll = 90 if pose.endswith('D') else 0
                    expected = Rotation.from_euler('xz', [roll, yaw], degrees=True).as_matrix()
                    np.testing.assert_allclose(rotation, expected, atol=1e-12)
                sx, sy, sz = np.abs(rotation) @ wdh
                x, y, z = target.translation
                assert abs(x) + sx/2 <= .6 and abs(y) + sy/2 <= .6
                assert z == pytest.approx(sz/2)
                assert verdict['accepted'] and verdict['volume_checked']
                assert verdict['geometry_digest'] == geometry.digest()
                assert verdict['support_ratio'] == pytest.approx(1.)
                assert verdict['supported_area_m2'] == pytest.approx(sx * sy)
                assert verdict['release_conservative_center_container'] == pytest.approx((x, y, z+.05))


def test_auto_matches_original_upright_order(controlled):
    wdh = (.55, .40, .25)
    reference = enumerate_placements(controlled.surface, wdh, 8, volume=controlled.volume)
    assert select(controlled, wdh, pose_id='auto', yaw_deg=None) == [
        row.container_from_box for row in reference]


@pytest.mark.parametrize('pose, yaw', [('WDH', 90), ('DWH', 180), ('WHD', 270), ('HWD', 0),
                                       ('DHW', 90), ('auto', 0), ('WDH', None), ('WDH', 360)])
def test_reject_heading_mismatch(controlled, pose, yaw):
    with pytest.raises(ValueError, match='HEADING'):
        select(controlled, (.55, .4, .25), pose_id=pose, yaw_deg=yaw)


def test_require_one_bound_snapshot_and_payload(controlled):
    request = dict(wdh=(.55, .4, .25), pose_id='WDH', yaw_deg=0)
    with pytest.raises(ValueError, match='SOURCE_MISMATCH'):
        select(replace(controlled, source=replace(controlled.source, map_revision=2)), **request)
    with pytest.raises(ValueError, match='INVALID_GEOMETRY'):
        shifted = replace(controlled.volume, origin_container=(-.58, -.6, 0.))
        select(replace(controlled, volume=shifted), **request)
    with pytest.raises(ValueError, match='GEOMETRY_BINDING_MISMATCH'):
        select(controlled, **request, geometry=known_geometry((.55, .4, .26)))


@pytest.mark.parametrize('unknown_layer', [1, 4, 5])
def test_unknown_in_settled_body_at_release_or_above(unknown_layer):
    # The settled box occupies layers 0..3. The 5 cm release gap raises it one layer.
    config = empty_config((.7, .6, .5), floor=.53, pitch=.05)
    nx, ny, nz = config.dimensions_xyz
    states = np.ones((nz, ny, nx), dtype=np.uint8)
    states[unknown_layer] = 0
    identity = dict(epoch=1, map_revision=1, observed_revision=1, last_integrated_stamp_ns=1,
                    geometry_hash=config.descriptor()['geometry_hash'],
                    config_digest=config.config_digest, clock_domain='ros')
    columns = [dict(x=x, y=y, active_count=nz, known_count=nz-1,
                    has_occupied=False, top_z=0.) for y in range(ny) for x in range(nx)]
    snapshot = assemble_snapshot(config, identity, 1, columns, states.tobytes(),
                                 scene_revision='slab', request_id='slab-query')
    report = {}
    targets = select(snapshot, (.45, .4, .2), pose_id='WDH', yaw_deg=0, diagnostics=report)
    if unknown_layer == 1:
        assert not targets and report['reject_histogram']['volume_unknown'] > 0
        assert sum(report['reject_histogram'].values()) == report['enumerated']
    elif unknown_layer == 4:
        assert not targets and report['reason'] == 'release_envelope_volume_unknown'
        assert all(not row['accepted'] for row in report['checks'])
    else:
        assert targets and all(t.translation[2] == pytest.approx(.63) for t in targets)
