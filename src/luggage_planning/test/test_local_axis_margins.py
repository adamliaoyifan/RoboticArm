"""Local-axis margin policy: suction-face resolution, asymmetric axes, legacy parity."""
import math

import pytest
from luggage_planning.planning_contract._base import ContractViolation
from luggage_description.payload_geometry.payload_envelope import (
    EnvelopeLimits, LocalAxisMarginPolicy, PlanarPaddingPolicy,
    build_envelope, departure_fields,
)
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.phase_geometry import carried_geometry
from luggage_description.payload_geometry.envelope_accounting import envelope_accounting
from luggage_description.payload_geometry.transport import geometry_to_message, geometry_from_message
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy

DIMENSIONS = (.5, .3, .2)
UPRIGHT = ((.08, -.03, -.125), (0., 0., 0., 1.))
INVERTED = ((.08, -.03, -.15), (1., 0., 0., 0.))


def policy(longitudinal=.045, lateral=.035, upper=.005, lower=.002):
    return LocalAxisMarginPolicy(longitudinal, lateral, upper, lower)


def tilted_quaternion(deg):
    angle = math.radians(deg)
    return (math.sin(angle / 2), 0., 0., math.cos(angle / 2))


def test_asymmetric_axes_pad_named_faces_of_the_actual_suction_face():
    translation, quaternion = UPRIGHT
    envelope = build_envelope(DIMENSIONS, translation, quaternion, policy())
    # Longitudinal and lateral pad both faces; height grows upper+lower.
    assert envelope.dimensions_wdh == pytest.approx((.59, .37, .207))
    # Contact (+Z) face is the physically upper face: +5 mm toward the tool.
    assert envelope.t_tcp_box_translation[2] == pytest.approx(translation[2] + .0015)
    contact_face = envelope.t_tcp_box_translation[2] + envelope.dimensions_wdh[2] / 2
    away_face = envelope.t_tcp_box_translation[2] - envelope.dimensions_wdh[2] / 2
    assert contact_face == pytest.approx(translation[2] + DIMENSIONS[2] / 2 + .005)
    assert away_face == pytest.approx(translation[2] - DIMENSIONS[2] / 2 - .002)
    assert envelope.t_tcp_box_quaternion_xyzw == quaternion
    assert envelope.limits.lower_margin_m == .002


def test_inverted_grasp_moves_the_upper_margin_to_the_box_lower_face():
    translation, quaternion = INVERTED
    envelope = build_envelope(DIMENSIONS, translation, quaternion, policy())
    assert envelope.dimensions_wdh == pytest.approx((.59, .37, .207))
    contact_face = envelope.t_tcp_box_translation[2] + envelope.dimensions_wdh[2] / 2
    away_face = envelope.t_tcp_box_translation[2] - envelope.dimensions_wdh[2] / 2
    assert contact_face == pytest.approx(translation[2] + DIMENSIONS[2] / 2 + .005)
    assert away_face == pytest.approx(translation[2] - DIMENSIONS[2] / 2 - .002)
    resolved = policy().resolve(DIMENSIONS, translation, quaternion)
    assert (resolved.upper_margin_m, resolved.lower_margin_m) == (.005, .002)


def test_tilted_contact_encloses_both_vertical_faces_with_the_larger_margin():
    translation = (.08, -.03, -.125)
    for tilt in (1e-6, 2., 35., 90.):
        quaternion = tilted_quaternion(tilt)
        resolved = policy().resolve(DIMENSIONS, translation, quaternion)
        # Face identity is undefined on tilt: 5 mm and 2 mm both apply both ways.
        assert resolved.envelope.dimensions_wdh == pytest.approx((.59, .37, .21))
        assert resolved.envelope.t_tcp_box_translation == pytest.approx(translation)
        assert (resolved.upper_margin_m, resolved.lower_margin_m) == (.005, .005)
        # The measured-orientation OBB still encloses every padded box corner.
        from luggage_description.payload_geometry.transforms import transform_point, invert_transform
        from itertools import product
        half = (DIMENSIONS[0]/2 + .045, DIMENSIONS[1]/2 + .035, DIMENSIONS[2]/2 + .005)
        inverse = invert_transform(resolved.envelope.t_tcp_box_translation,
                                   resolved.envelope.t_tcp_box_quaternion_xyzw)
        for sx, sy, sz in product((-1, 1), repeat=3):
            world = transform_point(translation, quaternion,
                                    (sx*half[0], sy*half[1], sz*half[2]))
            local = transform_point(*inverse, world)
            assert all(abs(v) <= d/2 + 1e-11 for v, d in
                       zip(local, resolved.envelope.dimensions_wdh))


def test_ambiguous_parallel_contact_refused_like_the_legacy_path():
    with pytest.raises(ContractViolation, match='CONTACT_FACE_AMBIGUOUS'):
        build_envelope(DIMENSIONS, (0, 0, 0), (0, 0, 0, 1), policy())
    with pytest.raises(ContractViolation, match='CONTACT_FACE_AMBIGUOUS'):
        build_envelope(DIMENSIONS, (0, 0, .02), (0, 0, 0, 1), policy())


@pytest.mark.parametrize('fields', [
    dict(longitudinal_margin_m=-.01), dict(lateral_margin_m=-.01),
    dict(upper_margin_m=-.001), dict(lower_margin_m=-.001),
    dict(longitudinal_margin_m=True), dict(lateral_margin_m='0.1'),
    dict(upper_margin_m=float('nan')), dict(lower_margin_m=float('inf')),
])
def test_invalid_margins_refused(fields):
    values = dict(longitudinal_margin_m=0., lateral_margin_m=0.,
                  upper_margin_m=0., lower_margin_m=0.)
    values.update(fields)
    with pytest.raises(ContractViolation, match='CONFIG_INVALID'):
        LocalAxisMarginPolicy(**values)


def test_loader_accepts_local_axis_keys_and_refuses_unknown_ones(tmp_path):
    path = tmp_path/'margins.yaml'
    path.write_text('longitudinal_margin_m: 0.045\nlateral_margin_m: 0.035\n'
                    'upper_margin_m: 0.005\nlower_margin_m: 0.002\n')
    loaded = load_attachment_geometry_policy(path)
    assert loaded == policy()
    path.write_text('longitudinal_margin_m: 0.045\nlateral_margin_m: 0.035\n'
                    'upper_margin_m: 0.005\n')
    with pytest.raises(ContractViolation, match='CONFIG_INVALID'):
        load_attachment_geometry_policy(path)
    path.write_text('longitudinal_margin_m: -0.045\nlateral_margin_m: 0.035\n'
                    'upper_margin_m: 0.005\nlower_margin_m: 0.002\n')
    with pytest.raises(ContractViolation, match='CONFIG_INVALID'):
        load_attachment_geometry_policy(path)


def test_loader_legacy_configs_resolve_unchanged(tmp_path):
    planar = tmp_path/'planar.yaml'
    planar.write_text('planar_padding_m: 0.01\n')
    assert load_attachment_geometry_policy(planar) == PlanarPaddingPolicy(0.01)
    envelope = tmp_path/'envelope.yaml'
    envelope.write_text('yaw_half_range_deg: 5\nsize_growth_fraction_wdh: [0.1,0.1,0.1]\n'
                        'position_half_range_tool_xy_m: [0,0]\n'
                        'away_from_contact_position_error_m: 0.005\n')
    loaded = load_attachment_geometry_policy(envelope)
    assert type(loaded) is EnvelopeLimits


def test_freeze_binds_measured_inputs_and_refuses_tampering():
    translation, quaternion = UPRIGHT
    geometry = freeze_geometry(DIMENSIONS, translation, quaternion, policy())
    assert geometry.measured_dimensions_wdh == DIMENSIONS
    assert geometry.t_tool_box_translation == translation
    assert geometry.conservative.limits.lower_margin_m == .002
    from dataclasses import replace
    with pytest.raises(ContractViolation, match='BINDING_MISMATCH'):
        replace(geometry, measured_dimensions_wdh=(.55, .35, .2))


def test_carried_phase_geometry_keeps_the_full_padded_box():
    translation, quaternion = UPRIGHT
    geometry = freeze_geometry(DIMENSIONS, translation, quaternion, policy())
    phase = carried_geometry(geometry, object_id='box', measurement_id='measured-1')
    assert phase.collision_dimensions_wdh == pytest.approx((.59, .37, .207))
    # Collision centre sits 1.5 mm above the nominal centre along box +Z.
    assert phase.box_from_collision_translation == pytest.approx((0., 0., .0015))
    ((source_name, source_json),) = phase.uncertainty_sources
    assert source_name == 'attachment_error_model'
    import json
    assert json.loads(source_json)['lower_margin_m'] == .002


@pytest.mark.parametrize('pose', [UPRIGHT, INVERTED, ((.08, -.03, -.125), tilted_quaternion(3.))])
def test_wire_and_accounting_roundtrip(pose):
    from rclpy.serialization import serialize_message, deserialize_message
    geometry = freeze_geometry(DIMENSIONS, *pose, policy())
    message = geometry_to_message(geometry)
    assert geometry_from_message(deserialize_message(serialize_message(message), type(message))) == geometry
    message.away_from_contact_position_error_m += .001
    with pytest.raises(ContractViolation):
        geometry_from_message(message)
    phase = carried_geometry(geometry, object_id='box', measurement_id='measured-1')
    from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
    authority = PlacedGeometry(phase, 'world', (0., 0., 0.), (0., 0., 0., 1.))
    audit = envelope_accounting(geometry, authority)
    assert audit['height_growth_mode']=='local_axis_faces'
    assert audit['stages'][-1]['bounds']==audit['stages'][-2]['bounds']


def test_only_local_policy_binds_departure():
    def fields(policy, pose=UPRIGHT):
        return departure_fields(freeze_geometry(DIMENSIONS, *pose, policy).conservative)
    assert fields(PlanarPaddingPolicy(.01)) == {}
    assert fields(EnvelopeLimits(0., (.04, .04, 0.), (0., 0.), 0.)) == {}
    assert fields(policy()) == {'lower_margin_m': .002}
    assert fields(policy(), (UPRIGHT[0], tilted_quaternion(3.))) == {'lower_margin_m': .005}
