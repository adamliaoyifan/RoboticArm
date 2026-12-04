"""Deterministic physical-opening and soft-route behavioral controls."""
from types import SimpleNamespace

import numpy as np
import pytest

from luggage_planning.joint_operation.aperture_crossings import crossing_witnesses
from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry
from luggage_planning.joint_operation.aperture_guidance import ApertureGuidedRouter
from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.shared_search_ports import shared_aperture_router
from luggage_planning.placement_prior.contracts import Transform


IDENTITY = Transform((0.,0.,0.),(0.,0.,0.,1.))


def fixture():
    aperture = ApertureGeometry(((0.,-1.,0.),(0.,1.,0.),(0.,1.,2.),(0.,-1.,2.)),(1.,0.,0.))
    geometry = SimpleNamespace(conservative=SimpleNamespace(dimensions_wdh=(.2,.2,.2),
        t_tcp_box_translation=(0.,0.,0.),t_tcp_box_quaternion_xyzw=(0.,0.,0.,1.)))
    forward = lambda q:Transform(tuple(q[:3]),(0.,0.,0.,1.))
    rows = ((-.5,0.,1.,0.,0.,6.2),(.5,0.,1.,0.,0.,6.2),
            (-.5,0.,1.,0.,0.,6.2),(.5,0.,1.,0.,0.,6.2))
    return aperture, geometry, forward, rows


def test_multiple_crossings_keep_direction_and_original_winding():
    aperture, geometry, forward, rows = fixture()
    complete, _, crossings = crossing_witnesses(rows,aperture,geometry,forward)
    assert complete and [c['direction'] for c in crossings] == ['in','out','in']
    assert all(c['joints'][5] == 6.2 for c in crossings)
    assert all(abs(forward(c['joints']).translation[0]) <= 1e-9 for c in crossings)


def test_sidewall_and_payload_section_cannot_masquerade_as_opening():
    aperture, geometry, forward, rows = fixture()
    outside = tuple((q[0],2.,*q[2:]) for q in rows)
    complete, reason, _ = crossing_witnesses(outside,aperture,geometry,forward)
    assert not complete and reason == 'PAYLOAD_CROSSING_OUTSIDE_APERTURE'
    geometry.conservative.dimensions_wdh=(.2,2.1,.2)
    complete, reason, _ = crossing_witnesses(rows,aperture,geometry,forward)
    assert not complete and reason == 'PAYLOAD_CROSSING_OUTSIDE_APERTURE'


def test_resource_limit_and_cancel_are_incomplete_not_geometric_rejection():
    aperture, geometry, forward, rows = fixture()
    complete, reason, _ = crossing_witnesses(rows,aperture,geometry,forward,maximum_rows=5)
    assert not complete and reason == 'APERTURE_WITNESS_RESOURCE_LIMIT'
    clock = [0]
    def stopped():
        clock[0] += 1
        return clock[0] > 4
    complete, reason, _ = crossing_witnesses(rows,aperture,geometry,forward,stopped=stopped)
    assert not complete and reason == 'CANCELLED_OR_DEADLINE'


def router_fixture(*, native_success=True):
    aperture, geometry, forward, rows = fixture()
    calls, ik_calls = [], []
    def connect(*args,**kwargs):
        calls.append((args,kwargs))
        return GeometricConnection(native_success,native_success,'CHECKED' if native_success else 'DEADLINE',
            rows if native_success else (),400 if native_success else 0)
    connections = SimpleNamespace(connect=connect,max_edge_s=5.)
    def refine(*args,**kwargs):
        ik_calls.append((args,kwargs))
        return SimpleNamespace(success=True,complete=True,reason='CHECKED_IK',joints=(0.,0.,1.,0.,0.,6.2))
    def tcp(q,path):
        matrix=np.eye(4);matrix[:3,3]=q[:3];return matrix
    model=SimpleNamespace(urdf=SimpleNamespace(tcp=tcp),path=(),position_tolerance_m=.001)
    candidate=SimpleNamespace(scenes=SimpleNamespace(carry=SimpleNamespace(world_from_container=IDENTITY)),
        predicted_attachment=geometry,world_from_release_tool=forward(rows[-1]))
    router=ApertureGuidedRouter(aperture,model,SimpleNamespace(refine=refine),connections,
        max_points=6,max_seeds=3,clock=lambda:0.)
    return router,candidate,rows,calls,ik_calls


def test_soft_router_runs_one_whole_connection_and_allows_three_crossings():
    router,candidate,rows,calls,ik_calls=router_fixture()
    trace=[]
    result=router.connect(candidate,rows[0],rows[-1],request_id='read-only',deadline=100.,
        cancelled=lambda:False,trace=trace)
    assert result.success and result.positions == rows and not result.required_positions
    assert len(calls)==1 and len(ik_calls)==4
    assert calls[0][1]['guide_positions'] == ((0.,0.,1.,0.,0.,6.2),)
    event=next(item for item in trace if item[0]=='aperture_actual_crossings')
    assert [w['direction'] for w in event[3]] == ['in','out','in']


def test_failed_whole_connection_has_no_implicit_ordered_retry():
    router,candidate,rows,calls,_=router_fixture(native_success=False)
    result=router.connect(candidate,rows[0],rows[-1],request_id='refused',deadline=100.,
        cancelled=lambda:False,trace=[])
    assert not result.success and result.reason=='DEADLINE' and len(calls)==1


def test_missing_legal_ik_hints_keeps_the_explicit_global_whole_search():
    router,candidate,rows,calls,_=router_fixture()
    router.ik.refine=lambda *args,**kwargs:SimpleNamespace(
        success=False,complete=False,reason='NO_CURRENT_HINT')
    trace=[]
    result=router.connect(candidate,rows[0],rows[-1],request_id='global',deadline=100.,
        cancelled=lambda:False,trace=trace)
    assert result.success and len(calls)==1
    assert calls[0][1].get('guide_positions',())==()
    assert ('aperture_sampling','NO_CURRENT_GUIDES_GLOBAL_ONLY',0,4) in trace


def test_shared_router_preserves_policy_and_independent_timed_path_gate():
    router,candidate,rows,_,_=router_fixture()
    clone=shared_aperture_router(router,router.connections)
    assert type(clone) is ApertureGuidedRouter
    knots=[SimpleNamespace(positions=q,velocities=(0.,)*6,accelerations=(0.,)*6) for q in rows]
    assert clone.has_leg_plane_witness(SimpleNamespace(knots=knots),candidate)
    knots[1].velocities=(.01,0.,0.,0.,0.,0.)
    assert not clone.has_leg_plane_witness(SimpleNamespace(knots=knots),candidate)


def test_invalid_joint_rows_are_not_silently_normalized():
    aperture,geometry,forward,rows=fixture()
    with pytest.raises(ValueError):
        crossing_witnesses((rows[0],(float('nan'),*rows[-1][1:])),aperture,geometry,forward)
