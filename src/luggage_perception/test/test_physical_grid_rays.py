"""Analytical measured-ray oracles, independent of legacy band clipping."""
import numpy as np
import pytest
from luggage_perception.physical_grid_rays import measured_free_cells
from luggage_perception.cargo_volume_mapper import CargoVolumeMapper, FREE, OCCUPIED, UNKNOWN
from luggage_perception.physical_depth_input import PhysicalRangePolicy, prepare_physical_depth
from luggage_perception.cargo_physical_ingress import declare_physical_inputs
from test_cargo_physical_ingress import Host


@pytest.mark.parametrize('origin,end,expected', [
    ((-1.,.5,.5),(1.5,.5,.5),{0}),
    ((4.,.5,.5),(1.5,.5,.5),{2}),
    ((-1.,-1.,.5),(2.5,2.5,.5),{0,4}),
    ((-1.,3.,.5),(4.,3.,.5),set()),
    ((-1.,.5,.5),(4.,.5,.5),{0,1,2}),
    ((.95,.5,.5),(1.05,.5,.5),{0}),
    ((.3,.5,.5),(.8,.5,.5),set()),
    ((2.,.5,.5),(.5,.5,.5),{1}),
])
def test_native_dda_exact_cell_oracle(origin,end,expected):
    assert measured_free_cells(origin,end,(3,3,3),bytes([1]*27)) == expected


def test_dda_against_independent_per_voxel_segment_intersections(tmp_path):
    rng=np.random.default_rng(20261114)
    shape=(4,4,4)
    active=bytes(int(i%7!=0) for i in range(64))
    pairs=rng.uniform(-2.,6.,size=(256,2,3))
    for case,(origin,end) in enumerate(pairs):
        expected=set()
        endpoint_cell=tuple(np.floor(end).astype(int))
        for z in range(4):
            for y in range(4):
                for x in range(4):
                    cell=(x,y,z); index=x+4*(y+4*z)
                    if not active[index] or cell==endpoint_cell:continue
                    low,high=0.,1.
                    for a,b,c in zip(origin,end,cell):
                        delta=b-a
                        if delta==0:
                            if not c<=a<c+1:high=-1.;break
                        else:
                            t0,t1=sorted(((c-a)/delta,(c+1-a)/delta))
                            low,high=max(low,t0),min(high,t1)
                    if high>low:expected.add(index)
        actual=measured_free_cells(origin,end,shape,active)
        if actual!=expected:
            np.savez(tmp_path/('dda_case_%d.npz'%case),origin=origin,end=end,
                expected=sorted(expected),actual=sorted(actual),active=list(active))
        assert actual==expected, (case,origin,end,expected,actual)


def at(mapper, point):
    cell = mapper._local_to_voxel(*mapper._world_to_local(*point))
    return mapper.state_at(mapper._index(*cell))


@pytest.mark.parametrize('resolution', [.01,.02,.05])
@pytest.mark.parametrize('end', [(0.,.005,.105),(.095,.005,.105),
                                (0.,.095,.105),(0.,.005,.005)])
def test_ordinary_near_face_returns_always_contribute_hits(resolution,end):
    m= CargoVolumeMapper((.2,.2,.2),(0.,0.,.1),0.,resolution)
    for _ in range(5):
        detail=m.integrate_physical_rays([end],(-.3,.005,.105))
        assert detail['hits']==1
    assert at(m,end)==OCCUPIED


@pytest.mark.parametrize('occupied_before', [False,True])
def test_structure_terminal_does_not_clear_its_cell_or_space_behind(occupied_before):
    m=CargoVolumeMapper((.2,.2,.2),(0.,0.,.1),0.,.02)
    end=(.035,.005,.105); origin=(-.3,.005,.105)
    if occupied_before:
        for _ in range(5):m.integrate_physical_rays([end],origin)
    for _ in range(10):
        detail=m.integrate_physical_rays([end],origin,structure_terminal=(1,))
        assert detail['hits']==0
    assert at(m,end)==(OCCUPIED if occupied_before else UNKNOWN)
    assert at(m,(.075,.005,.105))==UNKNOWN
    assert at(m,(-.075,.005,.105))==FREE


def test_normal_hit_wins_over_other_ray_and_calibrated_label_same_cell():
    m=CargoVolumeMapper((.2,.2,.2),(0.,0.,.1),0.,.02)
    points=[(.035,.005,.105),(.075,.005,.105),(.036,.005,.105)]
    for _ in range(5):
        detail=m.integrate_physical_rays(points,(-.3,.005,.105),structure_terminal=(0,0,1))
    assert detail['hits']==2 and at(m,points[0])==OCCUPIED


def test_outside_hull_endpoint_clips_ray_without_fabricating_a_hit():
    m=CargoVolumeMapper((.2,.2,.2),(0.,0.,.1),0.,.02)
    for _ in range(5):
        detail=m.integrate_physical_rays([(.2,.005,.105)],(-.3,.005,.105))
    assert detail['hits']==0 and at(m,(.095,.005,.105))==FREE
    assert at(m,(.035,.075,.105))==UNKNOWN


def test_ray_budget_rotates_but_retains_all_ordinary_hits():
    m=CargoVolumeMapper((.2,.2,.2),(0.,0.,.1),0.,.02,max_raycast_points=1)
    points=[(.075,-.035,.105),(.075,.035,.105)]
    for _ in range(10):
        result=m.integrate_physical_rays(points,(-.3,0.,.105))
        assert result['rays']==1 and result['hits']==2
    assert at(m,(-.035,-.025,.105))==FREE
    assert at(m,(-.035,.025,.105))==FREE


def test_lidar_matches_finite_nonzero_owner_admission_without_optical_crop():
    points=np.array([(0.,0.,.1),(0.,0.,7.),(0.,0.,-1.),(0.,0.,0.),(0.,0.,np.nan)])
    out, labels, counts=prepare_physical_depth(points,(0.,0.,0.),np.eye(3),
        'lidar',PhysicalRangePolicy(.52,6.),(1,0,0,0,0))
    np.testing.assert_array_equal(out,points[:3])
    assert labels==(1,0,0) and counts['zero']==1 and counts['nonfinite']==1
    config=declare_physical_inputs(Host(dict(physical_lidar_topic='masked',physical_lidar_frame='lidar')))
    assert config['lidar_filter_policy']=='finite_nonzero_xyz'
