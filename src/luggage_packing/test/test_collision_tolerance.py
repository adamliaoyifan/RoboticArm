import numpy as np
import pytest
from luggage_description.collision_policy import PENETRATION_TOLERANCE_M, contact_allowed
from luggage_packing.placement_geometry import boxes_overlap

@pytest.mark.parametrize('depth,expected', [(1e-8,False),(.0005,False),(.000999,False),(.001001,True),(.01,True)])
@pytest.mark.parametrize('angle',[0.,.4,1.2])
def test_known_object_collision_threshold_in_rotated_query(depth,expected,angle):
    # Rotate both the world and query before expressing the pair in object-local coordinates.
    c,s=np.cos(angle),np.sin(angle)
    r=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
    centre=r@np.array([1.-depth,0.,0.])
    assert bool(boxes_overlap([[0.,0.,0.]],np.full(3,.5),r.T@centre,[1.,1.,1.],r.T@r,
        penetration_tolerance_m=PENETRATION_TOLERANCE_M)[0]) is expected

def test_provenance_and_unknown_geometric_queries_remain_strict_by_default():
    assert boxes_overlap([[0.,0.,0.]],[.5,.5,.5],[.9995,0.,0.],[1.,1.,1.],np.eye(3))[0]
    assert not contact_allowed(float('nan'))
    assert not contact_allowed(float('inf'))
    assert contact_allowed(.001)
    assert not contact_allowed(.001001)
