"""Wire-level semantics: generated messages and existing strict frame admission."""
from dataclasses import replace
import json
import pytest
from geometry_msgs.msg import Pose
from luggage_mapping.source import OperationMapSource
from luggage_msgs.srv import PreparePlacementPriorV2
from luggage_planning.place.place_service import pose_message, _admit_grasp
from luggage_planning.placement_prior.contracts import Snapshot, Transform
from luggage_planning.placement_prior.surface import ConfirmedSurface
from luggage_planning.placement_prior.requests import decode_request, encode_choices
from luggage_planning.placement_prior.core import compute_prior, CollisionVerdict

I=Transform((0,0,0),(0,0,0,1))


def placement_source(surface):
    return OperationMapSource(
        scene_revision=surface.identity.scene_revision, geometry_hash=surface.geometry_hash,
        epoch='3', map_revision=surface.map_revision, observed_revision=7,
        last_integrated_stamp_ns=10**9, config_digest='a'*64, clock_domain='ros',
        validity_generation=1, content_sha256='b'*64)


def slot_record():
    return dict(contract_version=2,kind='pose',frame_id='container_link',length_unit='m',
        stamp_ns=0,time_basis='scene',scene_revision='cal',request_id='prior',
        reference='box_center',orientation_semantics='box_axis_pi',position=[1.,2.,.5],
        quaternion_xyzw=[0.,0.,0.,1.])


def query():
    msg=PreparePlacementPriorV2.Request()
    msg.request_id='prior';msg.measured=False;msg.geometry_hash='hull';msg.expected_map_revision=3
    msg.template_box_wdh=[.4,.3,.2];grasp=Pose();grasp.position.z=.1;grasp.orientation.x=1.;grasp.orientation.w=0.
    msg.template_box_from_tcp=[grasp];msg.slots=[pose_message(slot_record())]
    msg.max_slots=3;msg.candidate_limit=32;msg.budget_s=2.
    return msg


def test_template_wire_roundtrip_and_existing_grasp_consumer():
    from rclpy.serialization import serialize_message,deserialize_message
    msg=deserialize_message(serialize_message(query()),PreparePlacementPriorV2.Request)
    snap=Snapshot('cal',3,'hull','model',I,b'occ',b'scene')
    confirmed=ConfirmedSurface(b'{}',b'occ',b'{}')
    request=decode_request(msg,snap,confirmed)
    assert not request.measured
    class Clear:
        def check(self,*args,**kwargs):return CollisionVerdict(True,'CLEAR')
    result=compute_prior(request,Clear())
    choices=encode_choices(result,request)
    grasp=_admit_grasp(choices[0].grasp,'prior','cal')
    assert grasp['position']==[0.,0.,.1]
    assert grasp['quaternion_xyzw']==[1.,0.,0.,0.]
    assert choices[0].slot.pose.position.x==1.
    assert result.adopt(request)==()  # hypothetical is never execution authority


def test_reject_mismatched_map_and_wrong_slot_coordinate_frame():
    snap=Snapshot('cal',3,'hull','model',I,b'occ',b'scene')
    confirmed=ConfirmedSurface(b'{}',b'occ',b'{}');msg=query()
    msg.expected_map_revision=2
    with pytest.raises(ValueError,match='snapshot'):decode_request(msg,snap,confirmed)
    msg.expected_map_revision=3;msg.slots[0].identity.frame_id='world'
    with pytest.raises(ValueError,match='FRAME'):decode_request(msg,snap,confirmed)


def confirmed_grid(*, floor=.25, unknown=False):
    from luggage_description.container_geometry import cuboid_from_inner_size
    descriptor = cuboid_from_inner_size((1., 1., 1.), floor_z=floor).descriptor()
    record = dict(kind='surface', frame_id='container_link', height_datum='container_origin',
        geometry_hash=descriptor['geometry_hash'], map_revision=3,
        floor_z_container=floor, ceiling_z_container=floor+1.,
        resolution_m=.1, origin_xy_container=[-.5, -.5],
        surface_z_container=[[None if unknown else floor]*10 for _ in range(10)],
        state=[['unknown' if unknown else 'free']*10 for _ in range(10)],
        confidence=[['unknown' if unknown else 'sensor']*10 for _ in range(10)])
    # Old message datum fields are deliberately wrong: only its hull metadata
    # may enter candidate generation, never its stale geometric grid values.
    metadata = dict(inner_size=[1.,1.,1.], geometry_descriptor=descriptor,
                    center_base=[99.,99.,99.], height=[[99.]*10 for _ in range(10)])
    return ConfirmedSurface(json.dumps(record).encode(), b'occ', json.dumps(metadata).encode())


def test_generated_slots_use_typed_height_datum():
    from luggage_planning.placement_prior.requests import enumerate_placements
    slots = enumerate_placements(confirmed_grid(), (.2,.2,.2), 3, volume=confirmed_volume())
    assert 0 < len(slots) <= 3
    for slot in slots:
        x,y,z = slot.container_from_box.translation
        assert -.5 < x < .5 and -.5 < y < .5
        assert z == pytest.approx(.35)
    # The floor's existence cannot authorize unobserved interior volume.
    unknown_slots = enumerate_placements(confirmed_grid(unknown=True), (.2,.2,.2), 3)
    assert unknown_slots == ()


def confirmed_volume():
    """Explicit measured-free volume fixture; never inferred from floor prior."""
    from types import SimpleNamespace
    return SimpleNamespace(dimensions_xyz=(10, 10, 10), origin_container=(-.5, -.5, .25),
        resolution_m=.1, states=bytes([1])*1000, active=[True]*1000)


def test_generated_slots_refuse_missing_hull_and_shifted_grid():
    from luggage_planning.placement_prior.requests import enumerate_placements
    confirmed = confirmed_grid()
    with pytest.raises(ValueError, match='geometry_descriptor'):
        enumerate_placements(replace(confirmed, confirmation_json=b'{"inner_size":[1,1,1]}'),
                             (.2,.2,.2), 3)
    record = confirmed.record()
    record['origin_xy_container'][0] += .1
    with pytest.raises(ValueError, match='centered'):
        enumerate_placements(replace(confirmed, record_json=json.dumps(record).encode()),
                             (.2,.2,.2), 3)


def test_target_admission_is_independent_of_rank_cap_but_requires_known_volume():
    from luggage_planning.placement_prior.requests import enumerate_placements, admit_placement_targets
    confirmed, volume = confirmed_grid(), confirmed_volume()
    targets = enumerate_placements(confirmed, (.2,.1,.2), 128, volume=volume)
    assert len(targets) == 128
    first = enumerate_placements(confirmed, (.2,.1,.2), 1, volume=volume)
    target = targets[-1].container_from_box
    assert target != first[0].container_from_box
    assert admit_placement_targets(confirmed, (.2,.1,.2), (target,), volume=volume) == (True,)
    for state in (0, 2):  # unknown or occupied never becomes authorized by ranking
        volume.states = bytes([state]) * len(volume.states)
        assert admit_placement_targets(confirmed, (.2,.1,.2), (target,), volume=volume) == (False,)
    volume = confirmed_volume()
    shifted = Transform(tuple(a + (.001 if i == 0 else 0.)
                              for i,a in enumerate(target.translation)), target.quaternion_xyzw)
    # A physically valid target need not belong to a regenerated search lattice.
    assert admit_placement_targets(confirmed, (.2,.1,.2), (shifted,), volume=volume) == (True,)
    outside = Transform((.6, target.translation[1], target.translation[2]),
                        target.quaternion_xyzw)
    assert admit_placement_targets(confirmed, (.2,.1,.2), (outside,), volume=volume) == (False,)
