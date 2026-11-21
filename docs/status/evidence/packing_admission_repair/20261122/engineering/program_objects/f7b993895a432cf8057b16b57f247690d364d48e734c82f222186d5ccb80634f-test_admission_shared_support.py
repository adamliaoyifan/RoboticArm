"""Support reuse must preserve pose decisions and pinned-snapshot ownership."""
import copy
import math

import pytest

from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_packing.placement_volume_query import KnownFreeVolume
from test_admission_replay import capture


def test_shared_support_preserves_different_footprints_and_thresholds(tmp_path):
    _,_,_,_,_,snapshot,_=capture(tmp_path/'fixture')
    surface=snapshot['surface']
    volume=KnownFreeVolume(snapshot['volume'])
    first=SelectedPoseAdmission(surface,(.2,.1,.2),volume_verifier=volume)
    for size in ((.2,.1,.2),(.1,.2,.3)):
        for ratio in (.6,.8):
            shared=SelectedPoseAdmission(surface,size,volume_verifier=volume,
                params={'min_support_ratio':ratio},support_model=first.support)
            independent=SelectedPoseAdmission(surface,size,volume_verifier=volume,
                params={'min_support_ratio':ratio})
            for x in (0.,.4,.6):
                for heading in range(4):
                    q=(0.,0.,math.sin(heading*math.pi/4),math.cos(heading*math.pi/4))
                    center=(x,0.,surface['geometry_descriptor']['floor_z']+size[2]/2)
                    assert shared.pose_verdict(center,q)==independent.pose_verdict(center,q)


def test_shared_support_refuses_a_different_snapshot_even_with_equal_arrays(tmp_path):
    _,_,_,_,_,snapshot,_=capture(tmp_path/'fixture')
    surface=snapshot['surface'];volume=KnownFreeVolume(snapshot['volume'])
    first=SelectedPoseAdmission(surface,(.2,.1,.2),volume_verifier=volume)
    with pytest.raises(ValueError,match='SAME_SURFACE_SUPPORT_REQUIRED'):
        SelectedPoseAdmission(copy.deepcopy(surface),(.2,.1,.2),volume_verifier=volume,
                              support_model=first.support)
