"""PR09b synthetic physical transitions with ROS VacuumCommandV2 records."""
from dataclasses import replace

import numpy as np
import pytest

from luggage_msgs.srv import VacuumCommandV2
from luggage_planning.attachment.attachment_geometry_transport import geometry_to_message
from luggage_planning.attachment.vacuum_gate import VacuumGate
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from luggage_newton.attachment_audit import AttachmentAudit, Contact
from luggage_newton.contact_surface import ContactSurface, axial_gap
from luggage_newton.entity import Cargo, Measurement, Phase
from research.newton_scene.carryon import Instance, RigidState, SOLID_SHA
from research.newton_scene.continuity import capture


@pytest.fixture
def case():
    cargo = Cargo(77)
    arrival = cargo.spawn()
    cargo.sync(arrival, Measurement(.54, .39, .24, 1, True, .1))
    target = arrival.model_name, arrival.generation
    body = Instance(*target, SOLID_SHA)
    tcp = RigidState(position_m=np.array([.01, 0., .125]),
                     orientation_xyzw=np.array([1., 0., 0., 0.]))
    contact = Contact(12, arrival, 'suction_contact_frame', True)
    request = VacuumCommandV2.Request(enable=True, box_id=target[0], generation=1,
                                      scene_revision='S1', request_id='seal')
    response = VacuumCommandV2.Response(success=True, has_measured_attachment=True)
    pose = response.measured_grasp
    pose.reference, pose.orientation_semantics = 'suction_contact_frame', 'box'
    identity = pose.identity
    identity.frame_id, identity.time_basis = pose.reference, 'scene'
    identity.length_unit, identity.contract_version = 'm', 2
    identity.request_id, identity.scene_revision = 'seal', 'S1'
    identity.stamp_valid, identity.stamp_ns = True, 120000000
    pose.pose.orientation.x, pose.pose.orientation.w = 1., 0.
    pose.pose.position.z = .12
    response.attached_box_wdh = [.54, .39, .24]
    response.conservative_geometry = geometry_to_message(freeze_geometry(
        (.54, .39, .24), (0., 0., .12), (1., 0., 0., 0.),
        EnvelopeLimits(5, (.1, .1, .1), (0., 0.), 0.)))
    face = np.array([[-.25, -.2, .125], [.25, -.2, .125], [0., .2, .125]])
    plate = np.array([[-.09, -.09, -.003], [.09, -.09, -.003], [0., .09, -.003]])
    audit = AttachmentAudit(cargo, VacuumGate(), ContactSurface(face, plate, (.09, .09)))
    return audit, body, dict(request=request, response=response, contact=contact,
                             before=capture(12, [body]), after=capture(12, [body], target), tcp=tcp)


@pytest.mark.parametrize('fault', ['no_touch', 'old_contact', 'wrong_part', 'wrong_box',
                                    'stale_request', 'gap', 'tilt', 'seal', 'no_ack'])
def test_refuse_invalid_attachment(case, fault):
    audit, _, args = case
    c = args['contact']
    if fault == 'no_touch':
        args['contact'] = None
    elif fault == 'old_contact':
        args['contact'] = replace(c, step=11)
    elif fault == 'wrong_part':
        args['contact'] = replace(c, frame='suction_panel/p03_0.stl')
    elif fault == 'wrong_box':
        args['contact'] = replace(c, arrival=Cargo(78).spawn())
    elif fault == 'stale_request':
        args['request'].generation = 2
    elif fault == 'gap':
        args['tcp'].position_m[2] += .06
    elif fault == 'tilt':
        args['tcp'].orientation_xyzw = np.array([0., 0., 0., 1.])
    elif fault == 'seal':
        args['contact'] = replace(c, sealed=False)
    else:
        args['after'] = args['before']
    with pytest.raises(ValueError):
        audit.attach(**args)
    assert not audit.can_carry


@pytest.mark.parametrize('fault', ['unmeasured', 'failed', 'wrong_request', 'wrong_dimensions'])
def test_postseal_refusal_does_not_detach(case, fault):
    audit, _, args = case
    response = args['response']
    if fault == 'unmeasured':
        response.has_measured_attachment = False
    elif fault == 'failed':
        response.success = False
    elif fault == 'wrong_request':
        response.measured_grasp.identity.request_id = 'old'
    else:
        response.attached_box_wdh = [.55, .4, .25]
    with pytest.raises(ValueError):
        audit.attach(**args)
    assert audit.cargo.phase is Phase.HELD and not audit.can_carry
    with pytest.raises(ValueError):
        audit.cargo.clear(audit.cargo.current)


@pytest.mark.parametrize('event', ['cancel_held', 'release', 'drop'])
def test_verified_switch_and_latched_stop(case, event):
    audit, body, args = case
    audit.attach(**args)
    assert audit.can_carry
    target = args['after'].held
    tcp = args['tcp']
    tcp.linear_m_s[:] = [.5, 0., .1]
    tcp.angular_rad_s[:] = [0., 0., 2.]
    body.state.linear_m_s[:] = [.5, -.02, .1]
    body.state.angular_rad_s[:] = tcp.angular_rad_s
    before = capture(14, [body], target)
    after = capture(14, [body], target if event == 'cancel_held' else None)
    release = release_pair(audit.target) if event == 'release' else None
    audit.switch(event, before, after, tcp, release=release)
    assert not audit.can_carry
    if event == 'cancel_held':
        assert audit.cargo.phase is Phase.HELD
    elif event == 'release':
        assert audit.cargo.phase is Phase.RELEASED
    else:
        with pytest.raises(ValueError):
            audit.cargo.finalize(audit.cargo.current)
    with pytest.raises(ValueError):
        audit.switch(event, before, after, tcp)


def test_failed_handoff_stops_carry_and_cannot_commit(case):
    audit, body, args = case
    audit.attach(**args)
    body.state.linear_m_s[0] = .25
    with pytest.raises(ValueError, match='discontinuous'):
        audit.switch('release', args['after'], capture(12, [body]), args['tcp'])
    assert not audit.can_carry and audit.cargo.phase is Phase.HELD


@pytest.mark.parametrize('fault', ['missing', 'stale', 'wrong_world', 'failed'])
def test_release_needs_actuator_receipt(case, fault):
    audit, _, args = case
    audit.attach(**args)
    request, response = release_pair(audit.target)
    if fault == 'missing':
        response = None
    elif fault == 'stale':
        request.expected_generation += 1
    elif fault == 'wrong_world':
        request.model_name = Cargo(88).spawn().model_name
    else:
        response.success = False
    with pytest.raises(ValueError, match='release receipt'):
        audit.switch('release', args['after'], args['before'], args['tcp'],
                     release=(request, response))
    assert not audit.can_carry
    with pytest.raises(ValueError):
        audit.cargo.finalize(audit.target)


def release_pair(arrival):
    from luggage_msgs.srv import ReleaseSimBox

    return (ReleaseSimBox.Request(model_name=arrival.model_name, expected_generation=arrival.generation),
            ReleaseSimBox.Response(success=True))


@pytest.mark.parametrize('offset', [.003, .000001, -.000001, -.003])
def test_geometry_cannot_be_replaced_by_seal_or_vacuum_gate(case, offset):
    audit, _, args = case
    args['tcp'].position_m[2] += offset
    with pytest.raises(ValueError, match='first contact|hard collision'):
        audit.attach(**args)
    assert not audit.can_carry


def test_first_contact_on_clipped_edge_with_all_vertices_outside():
    face = np.array([[[-2., -1., -2.], [2., -1., 2.], [0., 3., 0.]]])
    assert axial_gap(face, (.125, .125)) == pytest.approx(-.125)
    assert np.isinf(axial_gap(face + [4., 0., 0.], (.125, .125)))


def test_hard_plate_collision_invalidates_touch(case):
    audit, _, args = case
    face = np.array([[-.25, -.2, .125], [.25, -.2, .125], [0., .2, .125]])
    plate = np.array([[-.09, -.09, -.003], [.09, -.09, -.003], [0., .09, .003]])
    audit.surface = ContactSurface(face, plate, (.09, .09))
    with pytest.raises(ValueError, match="P04"):
        audit.attach(**args)
    assert not audit.can_carry
