"""Production admission issues a need only after all known hard gates pass."""
from types import SimpleNamespace as NS
from luggage_mapping.source import OperationMapSource
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from test_placement_prior_requests import confirmed_grid, confirmed_volume


def test_real_predicate_unknown_then_late_release_obstacle():
    geometry=freeze_geometry((.2,.1,.2),(0.,0.,.1),(1.,0.,0.,0.),EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
    v=confirmed_volume()
    v.source=OperationMapSource('scene','hull','1',3,1,1,'a'*64,'ros',1,'b'*64)
    states=bytearray(v.states)
    states[4+10*(4+10*0)]=0
    v.states=bytes(states)
    identity=Transform((0.,0.,0.),(0.,0.,0.,1.))
    target=Transform((0.,0.,.35),(0.,0.,0.,1.))
    gate=BoundPlacementAdmission(confirmed_grid(),v,identity,release_gap_m=.05,
                                 request_id='request',observation_id='domain')
    refused=gate.check(geometry,target,candidate_id='candidate')
    assert refused['reason']=='volume_unknown' and len(gate.observation_needs)==1
    assert gate.observation_needs[0]['keys']==((4,4,0),)
    # Same nominal unknown, but release box now intersects an occupied voxel.
    states[4+10*(4+10*2)]=2;v.states=bytes(states)
    gate=BoundPlacementAdmission(confirmed_grid(),v,identity,release_gap_m=.05,
                                 request_id='request',observation_id='domain')
    assert gate.check(geometry,target,candidate_id='candidate')['reason']=='volume_unknown'
    assert gate.observation_needs==[]
    assert gate.check(geometry,Transform((1.,0.,.35),(0.,0.,0.,1.)),candidate_id='outside')['reason']=='outside_hull'
    assert gate.observation_needs==[]


def test_retained_cargo_blocks_observation_recovery_for_repeated_candidates():
    from dataclasses import asdict, replace
    import json
    from test_canonical_cargo_geometry import authority
    geometry=freeze_geometry((.2,.1,.2),(0.,0.,.1),(1.,0.,0.,0.),EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
    volume=confirmed_volume()
    volume.source=OperationMapSource('scene','hull','1',3,1,1,'a'*64,'ros',1,'b'*64)
    states=bytearray(volume.states)
    states[4+10*(4+10*0)]=0
    volume.states=bytes(states)
    volume.evidence_sources = bytes([1])*len(states)
    confirmed = confirmed_grid()
    metadata = dict(confirmed.confirmation(), source='observer', observer_source=asdict(volume.source))
    confirmed = replace(confirmed, confirmation_json=json.dumps(metadata).encode())
    volume.cargo_geometry_json=(json.dumps(authority().record()),)
    identity=Transform((0.,0.,0.),(0.,0.,0.,1.))
    for batch in range(3):
        gate=BoundPlacementAdmission(confirmed,volume,identity,release_gap_m=.05,
            request_id='batch-'+str(batch),observation_id='domain')
        for candidate in range(8):
            verdict=gate.check(geometry,Transform((0.,0.,.35),(0.,0.,0.,1.)),
                               candidate_id=str(candidate))
            assert verdict['reason']=='volume_unknown'
            assert verdict['observation_recovery_policy']=='post_release_no_extra_views'
        assert gate.observation_needs==[]
