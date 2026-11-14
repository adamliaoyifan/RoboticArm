from types import SimpleNamespace
import numpy as np
from luggage_planning.placement_prior.ranking import rank_payload_clearance


def test_production_clearance_hint_cannot_promote_shallow_or_stack_over_deep_floor():
    states = np.ones((4, 4, 8), dtype=np.uint8)
    states[:, :, 6:] = 0
    volume = SimpleNamespace(dimensions_xyz=[8,4,4], states=states.ravel(),
        active=np.ones(states.size,dtype=bool), origin_container=[0,0,0], resolution_m=.1)
    rows = [dict(center_container=[.3,.2,.2], heading_theta=0., candidate_id='stack',
                 support_layer_z=.1, depth_m=.3),
            dict(center_container=[.3,.2,.1], heading_theta=0., candidate_id='shallow',
                 support_layer_z=0., depth_m=.3),
            dict(center_container=[.7,.2,.1], heading_theta=0., candidate_id='deep',
                 support_layer_z=0., depth_m=.7)]
    hints={}
    def record(identity,outside,blocked):hints[identity]=(outside,blocked)
    result = rank_payload_clearance(rows, [.1,.1,.1], volume, .05,
                                    preserve_packing_order=True,on_hint=record)
    assert [row['candidate_id'] for row in result] == ['deep', 'shallow', 'stack']
    assert {id(row) for row in result} == {id(row) for row in rows}
    assert hints['deep']==(False,True) and hints['shallow']==(False,False)


def test_clear_payload_precedes_deep_unknown_without_dropping_candidates():
    states = np.ones((4, 4, 8), dtype=np.uint8)
    states[:, :, 6:] = 0
    volume = SimpleNamespace(dimensions_xyz=[8,4,4], states=states.ravel(),
        active=np.ones(states.size,dtype=bool), origin_container=[0,0,0], resolution_m=.1)
    def candidate(x, identity):
        return dict(center_container=[x,.2,.2],heading_theta=0.,candidate_id=identity)
    rows = [candidate(.7,'deep'),candidate(.3,'clear-a'),candidate(.4,'clear-b')]
    original = states.copy()
    ranked = rank_payload_clearance(rows,[.1,.1,.1],volume,.05)
    assert [r['candidate_id'] for r in ranked] == ['clear-a','clear-b','deep']
    assert rows[0]['candidate_id']=='deep'
    assert np.array_equal(states, original)


def test_rotated_payload_and_margin_are_included():
    states=np.ones((3,6,6),dtype=np.uint8);states[:,4,:]=2
    volume=SimpleNamespace(dimensions_xyz=[6,6,3],states=states.ravel(),
        active=np.ones(states.size,dtype=bool),origin_container=[0,0,0],resolution_m=.1)
    wide=dict(center_container=[.3,.3,.15],heading_theta=0.,candidate_id='wide')
    tall=dict(wide,heading_theta=np.pi/2,candidate_id='rotated')
    assert rank_payload_clearance([tall,wide],[.3,.1,.1],volume,0.)==[wide,tall]


def test_existing_attachment_envelope_ranks_interior_before_wall_without_veto():
    from luggage_description.container_geometry import cuboid_from_inner_size
    from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
    from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
    hull=cuboid_from_inner_size((1.,1.,1.))
    volume=SimpleNamespace(dimensions_xyz=[10,10,10],states=bytes([1])*1000,
        active=[True]*1000,origin_container=[-.5,-.5,0.],resolution_m=.1)
    wall=dict(center_container=[.39,0.,.05],heading_theta=0.,candidate_id='wall')
    interior=dict(wall,center_container=[.25,0.,.05],candidate_id='interior')
    geometry=freeze_geometry((.2,.1,.1),(0.,0.,.05),(1.,0.,0.,0.),
        EnvelopeLimits(5.,(.1,.1,.1),(0.,0.),.005))
    rows=rank_payload_clearance([wall,interior],[.2,.1,.1],volume,.02,
        hull=hull,geometry=geometry,release_gap_m=.05,vertical_margin=0.)
    assert rows==[interior,wall]


def test_clear_release_does_not_hide_an_obstacle_on_the_local_descent():
    states=np.ones((8,5,10),dtype=np.uint8);states[4,2,2]=2
    volume=SimpleNamespace(dimensions_xyz=[10,5,8],states=states.ravel(),
        active=np.ones(states.size,dtype=bool),origin_container=[0.,0.,0.],resolution_m=.1)
    blocked=dict(center_container=[.25,.25,.15],heading_theta=0.,candidate_id='release-clear')
    clear=dict(blocked,center_container=[.65,.25,.15],candidate_id='descent-clear')
    rows=[blocked,clear]
    assert rank_payload_clearance(rows,[.1,.1,.1],volume,0.,release_gap_m=.05)==rows
    assert rank_payload_clearance(rows,[.1,.1,.1],volume,0.,release_gap_m=.05,
        approach_clearance_m=.3)==[clear,blocked]
    assert rows==[blocked,clear] and states[4,2,2]==2


def test_envelope_pose_not_nominal_yaw_controls_clearance_hint():
    """A rotated tool enclosure must not advertise its short axis as clearance."""
    states=np.ones((10,10,10),dtype=np.uint8)
    states[4:6,7,4:6]=2
    volume=SimpleNamespace(dimensions_xyz=[10]*3,states=states.ravel(),
        active=np.ones(states.size,dtype=bool),origin_container=[0.]*3,resolution_m=.1)
    class Geometry:
        conservative=SimpleNamespace(dimensions_wdh=(.6,.1,.1))
        def conservative_pose_at_box(self,center,quat):
            return center,(0.,0.,2**-.5,2**-.5)
    blocked=dict(center_container=[.5,.5,.5],heading_theta=0.,candidate_id='blocked')
    clear=dict(blocked,center_container=[.2,.5,.5],candidate_id='clear')
    hints={}
    rows=rank_payload_clearance([blocked,clear],[.6,.1,.1],volume,0.,
        geometry=Geometry(),on_hint=lambda identity,o,b:hints.update({identity:(o,b)}))
    assert rows==[clear,blocked]
    assert hints=={'blocked':(False,True),'clear':(False,False)}


def test_tilted_envelope_uses_projected_height_for_volume_and_hull():
    from luggage_description.container_geometry import cuboid_from_inner_size
    volume=SimpleNamespace(dimensions_xyz=[10]*3,states=bytes([1])*1000,
        active=[True]*1000,origin_container=[-.5,-.5,0.],resolution_m=.1)
    class Geometry:
        conservative=SimpleNamespace(dimensions_wdh=(.6,.1,.1))
        def conservative_pose_at_box(self,center,quat):
            return center,(0.,2**-.5,0.,2**-.5)
    high=dict(center_container=[0.,0.,.8],heading_theta=0.,candidate_id='high')
    middle=dict(high,center_container=[0.,0.,.5],candidate_id='middle')
    rows=rank_payload_clearance([high,middle],[.6,.1,.1],volume,0.,
        geometry=Geometry(),hull=cuboid_from_inner_size((1.,1.,1.)))
    assert rows==[middle,high]
