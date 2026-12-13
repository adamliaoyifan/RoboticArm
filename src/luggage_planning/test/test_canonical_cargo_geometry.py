"""Behavior controls for shared phase authority, old free and native scene input."""
from dataclasses import replace
import json
from types import SimpleNamespace
import numpy as np
import pytest
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_description.payload_geometry.phase_geometry import carried_geometry, PlacedGeometry, PhaseGeometry
from luggage_packing.placement_volume_query import KnownFreeVolume, UnknownBlockerProbe
from luggage_planning.placement_prior.cargo_scene import collision_object, validate_object, compose_cargo
from luggage_planning.placement_prior.contracts import Transform


def authority():
    attachment = freeze_geometry((.2,.2,.2), (0.,0.,-.1), (0.,0.,0.,1.),
        EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
    g = carried_geometry(attachment, object_id='cargo1', measurement_id='measurement1')
    g = g.retain_after_release('release_pending').retain_after_release('placed_retained')
    return PlacedGeometry(g, 'container_link', (.5,.5,.5), (0.,0.,0.,1.))


def evidence(item=None):
    item = item or authority()
    return dict(nx=10,ny=10,nz=10,resolution=.1,origin_xy=(0.,0.),floor_z=0.,
        states=bytes([1]*1000),active=(True,)*1000,evidence_sources=bytes([1]*1000),
        cargo_geometry_json=(json.dumps(item.record()),))


def test_phase_identity_is_immutable_and_margin_not_reapplied():
    item = authority()
    assert PlacedGeometry.from_record(json.loads(json.dumps(item.record()))) == item
    assert item.geometry.collision_dimensions_wdh == freeze_geometry((.2,.2,.2),
        (0.,0.,-.1),(0.,0.,0.,1.),EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.)).conservative.dimensions_wdh
    assert item.geometry.version == 3
    changed = item.geometry.record();changed['collision_dimensions_wdh']=(.3,.2,.2)
    with pytest.raises(ValueError, match='DIGEST_MISMATCH'):
        PhaseGeometry.from_record(changed)
    with pytest.raises(ValueError, match='QUALIFICATION_REQUIRED'):
        replace(item.geometry, phase='settled')
    with pytest.raises(ValueError, match='DUPLICATE'):
        replace(item.geometry, uncertainty_sources=(('sensor','a'),('sensor','b')))


def test_old_free_is_not_authorization_inside_exact_cargo():
    volume = KnownFreeVolume(evidence())
    assert volume({'center_container':(.5,.5,.5),'footprint':(.1,.1),'size':(.1,.1,.1)}) == 'volume_occupied'
    assert volume({'center_container':(.2,.5,.5),'footprint':(.1,.1),'size':(.1,.1,.1)}) is None
    assert volume.oriented_box((.5,.5,.5),(.1,.1,.1),np.eye(3)) == 'volume_occupied'
    assert UnknownBlockerProbe(volume).oriented_box((.5,.5,.5),(.1,.1,.1),np.eye(3)) == 'volume_occupied'


def test_model_projection_does_not_become_an_extra_padded_obstacle():
    data = evidence();states=bytearray(data['states']);sources=bytearray(data['evidence_sources'])
    for z in (4,5):
        for y in (4,5):
            for x in (4,5):states[x+10*(y+10*z)]=2;sources[x+10*(y+10*z)]=5
    data.update(states=bytes(states),evidence_sources=bytes(sources))
    volume = KnownFreeVolume(data)
    # True box ends x=.6; padding applies to sensor voxels only, not this object.
    assert volume.oriented_box((.65,.5,.5),(.08,.08,.08),np.eye(3),obstacle_margin_xyz=(.05,)*3) is None
    assert volume.oriented_box((.59,.5,.5),(.08,.08,.08),np.eye(3)) == 'volume_occupied'
    data['cargo_geometry_json']=()
    assert KnownFreeVolume(data).error == 'volume_evidence_unavailable'
    data=evidence();sources=bytearray(data['evidence_sources']);states=bytearray(data['states'])
    sources[0]=5;states[0]=2;data.update(evidence_sources=bytes(sources),states=bytes(states))
    assert KnownFreeVolume(data).error == 'volume_evidence_unavailable'


def test_unknown_and_sensor_hits_remain_blocking():
    for state, expected in ((0,'volume_unknown'),(2,'volume_occupied')):
        data=evidence();states=bytearray(data['states']);states[222]=state;data['states']=bytes(states)
        assert KnownFreeVolume(data).oriented_box((.25,.25,.25),(.05,)*3,np.eye(3)) == expected


def test_scene_transform_version_and_private_growth_refused():
    item=authority().transformed('world',(1.,2.,3.),(0.,0.,0.,1.))
    obj=collision_object(item);validate_object(obj,item)
    obj.primitives[0].dimensions[0]+=.01
    with pytest.raises(ValueError, match='AUTHORITY_MISMATCH'):validate_object(obj,item)
    obj=collision_object(item)
    changed=replace(item,geometry=replace(item.geometry,version=4,previous_digest=item.geometry.digest()))
    with pytest.raises(ValueError,match='VERSION_MISMATCH'):validate_object(obj,changed)
    obj=collision_object(item);obj.primitive_poses[0].position.x+=.01
    with pytest.raises(ValueError,match='AUTHORITY_MISMATCH'):validate_object(obj,item)


def test_scene_and_map_must_publish_matching_versions():
    from moveit_msgs.msg import PlanningScene
    item=authority();world=item.transformed('world',(0.,0.,0.),(0.,0.,0.,1.))
    scene=PlanningScene();scene.world.collision_objects=[collision_object(world)]
    volume=SimpleNamespace(cargo_geometry_json=(json.dumps(item.record()),))
    assert compose_cargo(scene,volume,Transform((0.,0.,0.),(0.,0.,0.,1.)))
    assert len(scene.world.collision_objects)==1
    scene.world.collision_objects=[]
    with pytest.raises(ValueError,match='PUBLICATION_INCOMPLETE'):
        compose_cargo(scene,volume,Transform((0.,0.,0.),(0.,0.,0.,1.)))
    pending=replace(item,geometry=replace(item.geometry,phase='release_pending'))
    volume.cargo_geometry_json=(json.dumps(pending.record()),)
    with pytest.raises(ValueError,match='TRANSITION_PENDING'):
        compose_cargo(scene,volume,Transform((0.,0.,0.),(0.,0.,0.,1.)))


def test_obb_authority_rotation_is_not_axis_aligned_nominal_substitution():
    g=replace(authority().geometry,nominal_dimensions_wdh=(.4,.1,.1),collision_dimensions_wdh=(.4,.1,.1))
    angle=np.pi/4;item=PlacedGeometry(g,'container_link',(.5,.5,.5),(0.,0.,np.sin(angle/2),np.cos(angle/2)))
    volume=KnownFreeVolume(evidence(item))
    assert volume.oriented_box((.62,.62,.5),(.03,)*3,np.eye(3))=='volume_occupied'
    assert volume.oriented_box((.62,.38,.5),(.03,)*3,np.eye(3)) is None


def test_released_authority_survives_phase_scene_materialization():
    from rclpy.serialization import serialize_message, deserialize_message
    from moveit_msgs.msg import PlanningScene
    from test_joint_operation_scenes import baseline
    from luggage_planning.joint_operation.scenes import build_operation_scenes
    attachment=freeze_geometry((.2,.2,.2),(0.,0.,-.1),(0.,0.,0.,1.),
        EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
    pending=replace(authority(),geometry=replace(authority().geometry,phase='release_pending'))
    world=pending.transformed('world',(0.,0.,0.),(0.,0.,0.,1.))
    source=baseline();scene=deserialize_message(source.scene_cdr,PlanningScene)
    scene.world.collision_objects=[o for o in scene.world.collision_objects if o.id!='pickup_box']
    scene.world.collision_objects.append(collision_object(world,alias='pickup_box'))
    source=replace(source,scene_cdr=serialize_message(scene))
    phases=build_operation_scenes(source,pickup_object_id='pickup_box',geometry=attachment,
        world_from_pick_box=Transform((1.,0.,0.),(0.,0.,0.,1.)),
        world_from_settled_box=Transform(world.nominal_translation,world.nominal_quaternion_xyzw))
    retreat=deserialize_message(phases.retreat.scene_cdr,PlanningScene)
    obj=next(o for o in retreat.world.collision_objects if o.id=='pickup_box')
    validate_object(obj,world,alias='pickup_box')
    assert json.loads(obj.type.key)['geometry']['digest']==world.geometry.digest()


def test_same_lease_model_projection_never_creates_observed_top_and_binds_version():
    from luggage_description.container_geometry import cuboid_from_inner_size
    from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
    from luggage_mapping.snapshot import same_native_collision_content
    hull=cuboid_from_inner_size((.2,.2,.2),floor_z=.53).descriptor()
    config=ObserverConfiguration(json.dumps(hull).encode(),.1,'a'*64,(2,2,2))
    identity=dict(epoch=1,map_revision=3,observed_revision=2,last_integrated_stamp_ns=10,
        geometry_hash=hull['geometry_hash'],config_digest='a'*64,clock_domain='ros')
    item=replace(authority(),nominal_translation=(0.,0.,.63))
    columns=[dict(x=x,y=y,active_count=2,known_count=2,has_occupied=False,top_z=0.)
        for x in range(2) for y in range(2)]
    kwargs=dict(scene_revision='scene',request_id='request',evidence_sources=bytes([5]*8),
        cargo_sensor_free_indices=tuple(range(8)))
    with pytest.raises(ValueError,match='CARGO_AUTHORITY_REQUIRED'):
        assemble_snapshot(config,identity,1,columns,[2]*8,**kwargs)
    first=assemble_snapshot(config,identity,1,columns,[2]*8,cargo_geometry_json=(json.dumps(item.record()),),**kwargs)
    assert all(row==[.53,.53] for row in first.surface.record()['surface_z_container'])
    assert first.volume.states==bytes([2]*8) and first.volume.cargo_sensor_free_indices==tuple(range(8))
    changed=replace(item,geometry=replace(item.geometry,version=4,previous_digest=item.geometry.digest()))
    second=assemble_snapshot(config,identity,1,columns,[2]*8,cargo_geometry_json=(json.dumps(changed.record()),),**kwargs)
    assert first.source.content_sha256!=second.source.content_sha256
    assert not same_native_collision_content(first,second)


@pytest.mark.parametrize('duplicate', ['scene', 'map'])
def test_private_scene_refuses_duplicate_owners(duplicate):
    from moveit_msgs.msg import PlanningScene
    item = authority()
    pose = Transform((0., 0., 0.), (0., 0., 0., 1.))
    obj = collision_object(item.transformed('world', pose.translation, pose.quaternion_xyzw))
    scene = PlanningScene()
    scene.world.collision_objects = [obj] * (2 if duplicate == 'scene' else 1)
    volume = SimpleNamespace(cargo_geometry_json=(json.dumps(item.record()),) * (2 if duplicate == 'map' else 1))
    with pytest.raises(ValueError, match='DUPLICATE'):
        compose_cargo(scene, volume, pose)
