"""Prior provenance must survive the real surface/volume consumer boundary."""
import json
from dataclasses import replace
import pytest
from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_planning.placement_prior.volume import blocked_volume_runs
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume


def capture(*, structure=False, verified=False):
    hull=cuboid_from_inner_size((.2,.2,.2),floor_z=.53).descriptor()
    config=ObserverConfiguration(json.dumps(hull).encode(),.1,'a'*64,(2,2,2),'d'*64 if structure else '')
    identity=dict(epoch=1,map_revision=3,observed_revision=2,last_integrated_stamp_ns=100,
        geometry_hash=hull['geometry_hash'],config_digest='a'*64,clock_domain='ros',
        verified_empty_sha256='c'*64 if verified else '')
    states=[1]*8; sources=[4 if verified else 1]*8
    if structure:states[0],sources[0]=2,3
    columns=[dict(x=x,y=y,active_count=2,known_count=2,has_occupied=False,top_z=0.)
             for x in range(2) for y in range(2)]
    return assemble_snapshot(config,identity,1,columns,states,scene_revision='scene',request_id='request',
                             evidence_sources=sources)


def test_structural_cell_blocks_placement_and_full_arm_volume_but_is_not_support():
    snap=capture(structure=True)
    assert snap.volume.evidence_sources[0]==3
    surface=snap.surface.record()
    assert surface['surface_z_container'][0][0]==.53
    gate=KnownFreeVolume(evidence_from_volume(snap.volume))
    assert gate(dict(center_container=(-.05,-.05,.58),footprint=(.1,.1),size=(.1,.1,.1)))=='volume_occupied'
    # The same volume feeds the native full-arm scene conversion, not surface tops.
    runs=blocked_volume_runs(snap.volume,snap.surface)
    assert len(runs)==1 and runs[0][0][2]==pytest.approx(.58)
    assert all(row==[.53,.53] for row in surface['surface_z_container'])


def test_verified_region_never_claims_sensor_surface_confidence():
    snap=capture(verified=True)
    assert snap.source.observed_revision==2
    assert all(row==['verified_geometry']*2 for row in snap.surface.record()['confidence'])
    assert snap.volume.evidence_sources==bytes([4]*8)
