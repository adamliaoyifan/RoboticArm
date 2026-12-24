"""Analytic controls for prediction geometry, independent of scene fixtures."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_planning.geometry.observation_visibility import through_aperture, box_blocks, mesh_blocks


def aperture():
    return np.array([[0.,-1.,-1.],[0.,1.,-1.],[0.,1.,1.],[0.,-1.,1.]])


@pytest.mark.parametrize('transformed', [False,True])
def test_portal_passage_rejects_frame_and_nonentry_rays(transformed):
    origin=np.array([2.,0.,0.])
    targets=np.array([[-2.,0.,0.],[-2.,4.,0.],[1.,0.,0.],[0.,0.,0.],
                      [-2.,2.,0.],[-2.,0.,2.],[-2.,0.,-3.]])
    corners=aperture()
    axes=np.eye(3)
    if transformed:
        rotation=Rotation.from_euler('xyz',[.3,-.4,1.2]).as_matrix()
        shift=np.array([7.,-3.,5.])
        origin=origin@rotation.T+shift
        targets=targets@rotation.T+shift
        corners=corners@rotation.T+shift
        axes=axes@rotation.T
    assert through_aperture(origin,targets,corners,axes).tolist()==[True,False,False,False,False,False,False]


def test_portal_reverse_direction_is_not_entry():
    assert not through_aperture([-2.,0.,0.],[[2.,0.,0.]],aperture(),np.eye(3))[0]


@pytest.mark.parametrize('damage',['nan','duplicate','nonplanar','axes'])
def test_bad_portal_geometry_is_not_a_success(damage):
    corners,axes=aperture(),np.eye(3)
    if damage=='nan':corners[0,0]=np.nan
    elif damage=='duplicate':corners[0]=corners[1]
    elif damage=='nonplanar':corners[0,0]=.1
    else:axes[0]=axes[1]
    with pytest.raises(ValueError,match='STARTUP_VISIBILITY_'):
        through_aperture([2.,0.,0.],[[-2.,0.,0.]],corners,axes)


def test_box_uses_full_transforms_and_positive_segment_length():
    transform=np.eye(4)
    assert box_blocks([-2.,0.,0.],[[2.,0.,0.],[-1.1,0.,0.],[-1.,0.,0.]],transform,[1,1,1]).tolist()==[True,False,False]
    assert not box_blocks([-2.,1.,0.],[[2.,1.,0.]],transform,[1,1,1])[0]
    assert box_blocks([0.,0.,0.],[[2.,0.,0.]],transform,[1,1,1])[0]
    rotation=Rotation.from_euler('xyz',[.3,-.4,1.2]).as_matrix()
    transform[:3,:3]=rotation
    transform[:3,3]=[7,-3,5]
    origin=np.array([-2.,0.,0.])@rotation.T+transform[:3,3]
    target=np.array([[2.,0.,0.]])@rotation.T+transform[:3,3]
    assert box_blocks(origin,target,transform,[1,1,1])[0]


@pytest.mark.parametrize('reverse',[False,True])
@pytest.mark.parametrize('translated',[False,True])
def test_mesh_crossings_keep_boundary_rays_in_broad_phase(reverse,translated):
    triangle=np.array([[[0.,0.,1.],[2.,0.,1.],[0.,2.,1.]]])
    origin=np.array([.25,.25,0.])
    targets=np.array([[.25,.25,2.],[.25,.25,.5],[.25,.25,-2.],[8.,8.,2.],
                      [1.,.25,0.],origin,[-.25,.25,2.]])
    if reverse:triangle=triangle[:,::-1]
    if translated:
        shift=np.array([7,-3,5])
        origin,targets,triangle=origin+shift,targets+shift,triangle+shift
    assert mesh_blocks(origin,targets,triangle).tolist()==[True,False,False,False,False,False,True]


@pytest.mark.parametrize('kind',['target','mesh','box'])
def test_nonfinite_geometry_refuses(kind):
    with pytest.raises(ValueError,match='STARTUP_VISIBILITY_'):
        if kind=='target':through_aperture([2,0,0],[[np.nan,0,0]],aperture(),np.eye(3))
        elif kind=='mesh':mesh_blocks([0,0,0],[[0,0,2]],np.full((1,3,3),np.nan))
        else:box_blocks([0,0,0],[[0,0,2]],np.eye(4),[1,-1,1])
