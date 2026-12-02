"""Diagnostic unknown probing retains every occupied and inactive hard refusal."""
import numpy as np
from luggage_packing.placement_volume_query import KnownFreeVolume, UnknownBlockerProbe


def make():
    states=np.ones((4,4,4),dtype=np.uint8);states[1,1,1]=0
    return states,dict(resolution=.1,nx=4,ny=4,nz=4,origin_xy=(0.,0.),floor_z=.53,states=states)


def test_nominal_probe_is_readonly_and_does_not_authorize_real_unknown():
    states,evidence=make();real=KnownFreeVolume(evidence);probe=UnknownBlockerProbe(real)
    candidate=dict(center_container=(.2,.2,.73),footprint=(.2,.2),size=(.2,.2,.2))
    assert real(candidate)=='volume_unknown'
    assert probe(candidate) is None and probe.keys=={(1,1,1)} and probe.complete
    assert real(candidate)=='volume_unknown' and states[1,1,1]==0
    states[2,2,2]=2
    real=KnownFreeVolume(evidence);probe=UnknownBlockerProbe(real)
    assert real(candidate)=='volume_unknown' and probe(candidate)=='volume_occupied'


def test_rotated_release_probe_checks_occupied_after_unknown():
    states,evidence=make();states[2,2,2]=2
    real=KnownFreeVolume(evidence);probe=UnknownBlockerProbe(real)
    axes=np.eye(3)
    assert real.oriented_box((.2,.2,.73),(.2,.2,.2),axes)=='volume_unknown'
    assert probe.oriented_box((.2,.2,.73),(.2,.2,.2),axes)=='volume_occupied'
    assert probe.keys=={(1,1,1)}
