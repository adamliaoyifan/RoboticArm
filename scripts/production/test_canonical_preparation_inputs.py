"""Derived authorities cannot silently replace physical historical geometry."""
from dataclasses import replace
import copy
import hashlib
import json
import pytest
from moveit_msgs.msg import PlanningScene
from canonical_preparation_inputs import apply_frozen_authorities
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_description.payload_geometry.phase_geometry import carried_geometry, PlacedGeometry
from luggage_planning.placement_prior.cargo_scene import collision_object


def fixture(tmp_path):
    attachment=freeze_geometry((.2,.2,.2),(0.,0.,-.1),(0.,0.,0.,1.),EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
    phase=carried_geometry(attachment,object_id='joint-operation-placed:box',measurement_id='observed')
    phase=phase.retain_after_release('release_pending').retain_after_release('placed_retained')
    world=PlacedGeometry(phase,'world',(.5,.5,.5),(0.,0.,0.,1.))
    container=replace(world,frame_id='container_link')
    scene=PlanningScene();scene.world.collision_objects=[collision_object(world)]
    scene.world.collision_objects[0].type.db='';scene.world.collision_objects[0].type.key=''
    document=dict(schema='canonical-preparation-inputs-v1',input_manifest_sha256=hashlib.sha256(b'original').hexdigest(),
                  cases=[dict(authorities=[dict(world=world.record(),container=container.record())])])
    path=tmp_path/'derived.json';path.write_text(json.dumps(document))
    return path,scene,document


def test_derived_binding_preserves_shape_and_requires_original_manifest(tmp_path):
    path,scene,_=fixture(tmp_path)
    before=copy.deepcopy(scene.world.collision_objects[0])
    result=apply_frozen_authorities(path,b'original',0,scene,((0.,0.,0.),(0.,0.,0.,1.)))
    assert len(result)==1 and scene.world.collision_objects[0].type.db=='elfin:phase-geometry:v1'
    after=copy.deepcopy(scene.world.collision_objects[0]);after.type=before.type
    assert after==before
    with pytest.raises(ValueError,match='MANIFEST_MISMATCH'):
        apply_frozen_authorities(path,b'other',0,scene,((0.,0.,0.),(0.,0.,0.,1.)))


def test_wrong_world_geometry_or_container_transform_cannot_be_tagged(tmp_path):
    path,scene,_=fixture(tmp_path)
    with pytest.raises(ValueError):
        apply_frozen_authorities(path,b'original',0,scene,((.1,0.,0.),(0.,0.,0.,1.)))
    assert scene.world.collision_objects[0].type.db==''
    scene.world.collision_objects[0].primitives[0].dimensions[0]+=.01
    with pytest.raises(ValueError):
        apply_frozen_authorities(path,b'original',0,scene,((0.,0.,0.),(0.,0.,0.,1.)))


def test_missing_cargo_record_is_not_filled_from_defaults(tmp_path):
    path,scene,document=fixture(tmp_path)
    document['cases'][0]['authorities']=[];path.write_text(json.dumps(document))
    with pytest.raises(ValueError,match='COVERAGE_MISMATCH'):
        apply_frozen_authorities(path,b'original',0,scene,((0.,0.,0.),(0.,0.,0.,1.)))
