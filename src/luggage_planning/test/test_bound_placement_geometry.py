"""Independent geometry expectations across full contact transforms and phases."""
import itertools
import math

import numpy as np
import pytest

from luggage_planning.attachment.placement_geometry import placement_geometry
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from luggage_packing.placement_geometry import box_corners, rotation
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.placement_prior.requests import _placement_surface
from test_placement_prior_requests import confirmed_grid, confirmed_volume


@pytest.mark.parametrize('offset,tilt,heading',itertools.product((0.,.025),(0.,.02),range(4)))
def test_owner_and_packing_full_transform_vertices_agree(offset,tilt,heading):
    geometry = freeze_geometry((.2,.1,.2),(offset,0.,.1),
        (math.cos(tilt/2),0.,math.sin(tilt/2),0.),EnvelopeLimits(5.,(.1,.1,.1),(0.,0.),.005))
    view = placement_geometry(geometry)
    yaw = heading*math.pi/2
    q=(0.,0.,math.sin(yaw/2),math.cos(yaw/2))
    center=(.02,-.03,.35)
    actual,axes=view.at_release(center,q,.05)
    expected,quat=geometry.conservative_pose_at_box((.02,-.03,.40),q)
    assert view.geometry_digest==geometry.digest()
    assert np.max(np.abs(box_corners(actual,view.conservative_dimensions_wdh,axes)-
        box_corners(expected,geometry.conservative.dimensions_wdh,rotation(quat))))<=1e-9


def admission(*, growth=.1, occupied=False):
    volume=confirmed_volume()
    if occupied:
        states=np.frombuffer(volume.states,dtype=np.uint8).copy().reshape(10,10,10)
        states[1:4,4:6,6]=2
        volume.states=states.tobytes()
    geometry=freeze_geometry((.2,.1,.2),(0.,0.,.1),(1.,0.,0.,0.),
        EnvelopeLimits(0.,(growth,growth,growth),(0.,0.),.005))
    surface,_=_placement_surface(confirmed_grid())
    return SelectedPoseAdmission(surface,geometry.measured_dimensions_wdh,
        volume_verifier=KnownFreeVolume(evidence_from_volume(volume)),
        geometry=placement_geometry(geometry),release_gap_m=.05,params={'hull_margin':0.}),geometry


def test_release_enclosure_rejects_hull_without_enlarging_support():
    check,geometry=admission()
    # Nominal x reaches .5 exactly, whereas grown enclosure crosses the wall.
    candidate=check.candidate((.4,0.,.35),0.)
    assert check(candidate)=='release_envelope_outside_hull'
    safe=check.candidate((0.,0.,.35),0.)
    assert check(safe) is None
    detail=check.explain(safe)
    assert detail['geometry_digest']==geometry.digest()
    assert detail['bottom_z_floor_relative_container_m']==pytest.approx(0.)


def test_oriented_voxels_do_not_reject_only_aabb_corner_overlap():
    volume=confirmed_volume()
    states=np.frombuffer(volume.states,dtype=np.uint8).copy().reshape(10,10,10)
    states[2,3,6]=2
    volume.states=states.tobytes()
    check=KnownFreeVolume(evidence_from_volume(volume))
    axes=rotation((0.,0.,math.sin(math.pi/8),math.cos(math.pi/8)))
    assert check.oriented_box((0.,0.,.5),(.5,.04,.08),axes) is None
    assert check.oriented_box((.15,-.15,.5),(.5,.04,.08),axes)=='volume_occupied'


def test_unknown_and_inactive_cells_remain_obstacles_for_release():
    volume=confirmed_volume()
    volume.states=bytes([0])*len(volume.states)
    query=KnownFreeVolume(evidence_from_volume(volume))
    assert query.oriented_box((0.,0.,.5),(.2,.1,.2),np.eye(3))=='volume_unknown'
    assert query.oriented_box((.6,0.,.5),(.2,.1,.2),np.eye(3))=='volume_evidence_unavailable'
