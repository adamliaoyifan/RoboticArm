"""Support reuse must preserve pose decisions and pinned-snapshot ownership."""
import copy
import math

import numpy as np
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


def test_shared_support_keeps_obstacles_unknown_and_height_changes(tmp_path):
    _,_,_,_,_,snapshot,_=capture(tmp_path/'fixture')
    surface=snapshot['surface']
    surface['height'][5][5]=.1
    surface['state'][5][5]='occupied'
    surface['state'][2][2]='unknown'
    # Coherent coarse-volume fixture: one raised voxel and one unknown column.
    states=np.ones((10,10,10),dtype=np.uint8)
    states[0,5,5]=2
    states[:,2,2]=0
    volume=KnownFreeVolume(dict(snapshot['volume'],states=states.tobytes()))
    first=SelectedPoseAdmission(surface,(.2,.1,.2),volume_verifier=volume)
    observed=set()
    for size in ((.2,.1,.2),(.1,.1,.2)):
        shared=SelectedPoseAdmission(surface,size,volume_verifier=volume,support_model=first.support)
        independent=SelectedPoseAdmission(surface,size,volume_verifier=volume)
        for bottom in (0.,.1):
            for x,y in ((0.,0.),(.05,.05),(-.25,-.25),(.6,0.)):
                center=(x,y,surface['geometry_descriptor']['floor_z']+bottom+size[2]/2)
                for heading in range(4):
                    q=(0.,0.,math.sin(heading*math.pi/4),math.cos(heading*math.pi/4))
                    actual=shared.pose_verdict(center,q)
                    assert actual==independent.pose_verdict(center,q)
                    observed.add(actual['reason'])
    assert {None,'edge_occupied_overlap','volume_unknown','insufficient_support'}<=observed


def test_shared_support_refuses_a_different_snapshot_even_with_equal_arrays(tmp_path):
    _,_,_,_,_,snapshot,_=capture(tmp_path/'fixture')
    surface=snapshot['surface'];volume=KnownFreeVolume(snapshot['volume'])
    first=SelectedPoseAdmission(surface,(.2,.1,.2),volume_verifier=volume)
    with pytest.raises(ValueError,match='SAME_SURFACE_SUPPORT_REQUIRED'):
        SelectedPoseAdmission(copy.deepcopy(surface),(.2,.1,.2),volume_verifier=volume,
                              support_model=first.support)
