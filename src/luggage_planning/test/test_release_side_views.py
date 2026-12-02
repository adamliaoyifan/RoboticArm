from types import SimpleNamespace as NS
import numpy as np
from luggage_planning.joint_operation.release_side_views import missing_side_samples, visible_side_samples
from luggage_planning.placement_prior.contracts import Transform


def test_free_side_evidence_remains_a_view_target_without_map_writes():
    volume = NS(resolution_m=.02, origin_container=(-.5,-.5,.53),
                dimensions_xyz=(50,50,50), states=bytes([1])*125000)
    pose = Transform((0.,0.,.73),(0.,0.,2**-.5,2**-.5))
    points, normals = missing_side_samples(volume,pose,(.2,.3,.4))
    assert len(points) and points[:,2].min() < .55
    assert len(visible_side_samples(points,normals,(0.,-.5,.8))) > 0
    before = volume.states
    keys = np.floor((points-np.array(volume.origin_container))/.02).astype(int)
    data = bytearray(volume.states)
    for x,y,z in keys:data[x+50*(y+50*z)] = 2
    observed = NS(**{**volume.__dict__, 'states':bytes(data)})
    assert not len(missing_side_samples(observed,pose,(.2,.3,.4))[0])
    assert volume.states == before  # Predicted geometry never rewrites free to occupied.


def test_no_facing_samples_from_inside_box():
    points=np.array([[1.,0.,0.],[-1.,0.,0.]])
    assert len(visible_side_samples(points,points,(0.,0.,0.))) == 0
    assert visible_side_samples(points,points,(2.,0.,0.)).tolist() == [[1.,0.,0.]]
