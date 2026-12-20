"""Synthetic bounded-space controls; these do not qualify a real sensor model."""
import hashlib
import json
from dataclasses import replace
from types import SimpleNamespace as NS
import numpy as np
import pytest
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_description.payload_geometry.phase_geometry import carried_geometry, PlacedGeometry
from luggage_mapping.snapshot import MapVolume
from luggage_mapping.source import OperationMapSource
from luggage_mapping.receipt_window import FreshFreeTransitions
from luggage_planning.joint_operation.settled_geometry import (
    SpatialFreeErrorModel, qualify_settled_geometry, verify_removed_slabs,
)


def fixture(*, error=0., clear_x=6):
    attachment=freeze_geometry((.4,.4,.4),(0.,0.,-.2),(0.,0.,0.,1.),
        EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
    geometry=carried_geometry(attachment,object_id='cargo1',measurement_id='measured1')
    geometry=geometry.retain_after_release('release_pending').retain_after_release('placed_retained')
    previous=PlacedGeometry(geometry,'container_link',(.5,.5,.5),(0.,0.,0.,1.))
    source=OperationMapSource('scene','hull',1,10,8,1002,'a'*64,'ros',1,'b'*64)
    model=SpatialFreeErrorModel('scene','hull','a'*64,'1','ros',('camera',),(error,)*3,
        1000,2000,(('synthetic-calibration','c'*64),))
    states=np.full((10,10,10),2,dtype=np.uint8);states[:,:,clear_x:]=1
    indices=tuple(map(int,np.flatnonzero(states.ravel()==1)))
    volume=MapVolume(source,.1,(0.,0.,0.),(10,10,10),states.tobytes(),(True,)*1000,
        bytes([1]*1000),(json.dumps(previous.record()),))
    observed=NS(source=source,volume=volume)
    receipt=NS(sensor_id='camera',input_stamp_ns=1001)
    temporal=FreshFreeTransitions(True,'fixture',indices,(receipt,),'d'*64)
    return previous,observed,temporal,model


def test_qualified_free_slab_shrinks_once_with_independent_verification():
    old,observed,temporal,model=fixture()
    result=qualify_settled_geometry(old,observed,temporal,model,top_accepted=True)
    assert result.qualified, result.reason
    assert result.authority.geometry.phase=='settled'
    assert result.authority.geometry.version==old.geometry.version+1
    assert result.authority.geometry.previous_digest==old.geometry.digest()
    assert result.authority.geometry.collision_dimensions_wdh[0]==pytest.approx(.3)
    assert result.authority.geometry.nominal_dimensions_wdh==old.geometry.nominal_dimensions_wdh
    clear=np.zeros((10,10,10),bool);clear[:,:,6:]=True
    assert verify_removed_slabs(old,result.authority,clear,(0.,0.,0.),.1)
    # Independent verifier catches a removed slab that contains an unknown hole.
    clear[4,4,6]=False
    assert not verify_removed_slabs(old,result.authority,clear,(0.,0.,0.),.1)


def test_spatial_error_erodes_union_before_geometry_change():
    old,observed,temporal,model=fixture(error=.01,clear_x=5)
    result=qualify_settled_geometry(old,observed,temporal,model,top_accepted=True)
    assert result.qualified and result.authority.geometry.collision_dimensions_wdh[0]==pytest.approx(.3)
    assert result.proof['erosion_cells_xyz']==[1,1,1]


@pytest.mark.parametrize('change,reason',[
    ('missing','NEGATIVE_OBSERVATION_SPATIAL_ERROR_BOUND'),
    ('sensor','SPATIAL_CALIBRATION_SOURCE_MISMATCH'),
    ('epoch','SPATIAL_CALIBRATION_SOURCE_MISMATCH'),
    ('expired','SPATIAL_CALIBRATION_SOURCE_MISMATCH'),
    ('top','FRESH_TOP_ACCEPTANCE_REQUIRED'),
    ('temporal','FRESH_FREE_TEMPORAL_PROOF_REQUIRED'),
    ('authority','SETTLED_AUTHORITY_NOT_IN_CURRENT_SNAPSHOT'),
    ('occupied','FREE_PROOF_CURRENT_EVIDENCE_MISMATCH'),
])
def test_missing_or_mismatched_evidence_preserves_identical_authority(change,reason):
    old,observed,temporal,model=fixture();top=True
    if change=='missing':model=None
    elif change=='sensor':model=replace(model,sensor_ids=('other',))
    elif change=='epoch':model=replace(model,epoch='2')
    elif change=='expired':model=replace(model,valid_until_stamp_ns=1001);temporal.receipts[0].input_stamp_ns=1002
    elif change=='top':top=False
    elif change=='temporal':temporal=replace(temporal,qualified=False)
    elif change=='authority':observed.volume=replace(observed.volume,cargo_geometry_json=())
    elif change=='occupied':temporal=replace(temporal,cleared_indices=(444,))
    result=qualify_settled_geometry(old,observed,temporal,model,top_accepted=top)
    assert not result.qualified and result.reason==reason
    assert result.authority is old


def test_old_free_is_not_eligible_and_model_projection_can_retain_raw_proof():
    old,observed,temporal,model=fixture()
    no_new=replace(temporal,cleared_indices=())
    result=qualify_settled_geometry(old,observed,no_new,model,top_accepted=True)
    assert not result.qualified and result.authority is old
    states=bytearray(observed.volume.states);sources=bytearray(observed.volume.evidence_sources)
    for index in temporal.cleared_indices:states[index]=2;sources[index]=5
    observed.volume=replace(observed.volume,states=bytes(states),evidence_sources=bytes(sources),
        cargo_sensor_free_indices=temporal.cleared_indices)
    assert qualify_settled_geometry(old,observed,temporal,model,top_accepted=True).qualified


def test_qualification_never_erases_unknown_outside_grid():
    old,observed,temporal,model=fixture(clear_x=6)
    # Existing conservative envelope extends below the observation domain.
    previous=replace(old,nominal_translation=(.5,.5,.1))
    observed.volume=replace(observed.volume,cargo_geometry_json=(json.dumps(previous.record()),))
    result=qualify_settled_geometry(previous,observed,temporal,model,top_accepted=True)
    # Below-domain part spans the full X extent, so side shrinking is forbidden.
    assert not result.qualified and result.authority is previous


def test_calibration_artifact_hash_is_checked(tmp_path):
    from dataclasses import asdict
    _,_,_,model=fixture();artifact=tmp_path/'proof.txt';artifact.write_text('synthetic only')
    model=replace(model,calibration_artifacts=(('proof.txt',hashlib.sha256(artifact.read_bytes()).hexdigest()),))
    path=tmp_path/'model.json';path.write_text(json.dumps(dict(schema='settled-free-space-calibration-v1',**asdict(model))))
    assert SpatialFreeErrorModel.load(path)==model
    artifact.write_text('changed')
    with pytest.raises(ValueError,match='ARTIFACT_MISMATCH'):SpatialFreeErrorModel.load(path)


def engineering_request():
    """Exercise the real qualification, transition, writer and ROS serialization."""
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_mapping.observer import ObserverSnapshotPort
    from luggage_planning.joint_operation.cargo_transition import _publish
    from luggage_planning.joint_operation.spatial_error_policy import SpatialErrorPolicy

    operation = '1' * 64
    old, observed, temporal, _ = fixture(clear_x=5)
    old = replace(old, nominal_translation=(0., 0., .5), geometry=replace(
        old.geometry, object_id='joint-operation-placed:' + operation))
    observed.volume = replace(observed.volume, origin_container=(-.5, -.5, 0.),
                              cargo_geometry_json=(old.state_json(),))
    policy = SpatialErrorPolicy(1, 'engineering_assumption', 'container_link',
                                (.01,)*3, ('camera',), 'synthetic control')
    result = qualify_settled_geometry(old, observed, temporal,
                                      policy.bind(observed.source, temporal), top_accepted=True)
    assert result.qualified, result.reason
    sent = []

    def capture(client, request, deadline, label):
        sent.append(deserialize_message(serialize_message(request), type(request)))
        return NS(status='OK', identity=NS(map_revision=11))

    writer = object.__new__(ObserverSnapshotPort)
    writer.canonical_geometry = True
    writer._cargo_writer = object()
    writer.call = capture
    ports = NS(plan=NS(plan_digest=operation), map_port=writer, deadline=10.,
               record=lambda name, data: None)
    _publish(ports, result.authority, old, source=observed.source, proof=result.proof)
    request, = sent
    return request, result.authority


def test_observer_hashes_the_complete_transmitted_negative_space_proof():
    request, candidate = engineering_request()
    state = json.loads(json.loads(request.update_json)['state_json'])
    proof = json.loads(request.shrink_proof_json)
    assert 'candidate' not in proof
    assert proof['spatial_model']['error_bound_xyz_m'] == [.01]*3
    digest = hashlib.sha256(request.shrink_proof_json.encode()).hexdigest()
    assert digest == state['geometry']['qualification_id'] == candidate.geometry.qualification_id
    assert ('settled_negative_space', digest) in candidate.geometry.uncertainty_sources
    assert hashlib.sha256((request.shrink_proof_json + ' ').encode()).hexdigest() != digest
