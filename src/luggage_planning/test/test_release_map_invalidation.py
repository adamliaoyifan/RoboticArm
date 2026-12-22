"""Release bounds revoke prior authority; predicted targets never become hits."""
from dataclasses import replace
from types import SimpleNamespace as NS
import math
import pytest

from luggage_mapping.source import OperationMapRefresh, OperationMapSource
from luggage_planning.joint_operation.release_map_invalidation import released_envelope_bounds, invalidate_released_region
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits


def geometry():
    return freeze_geometry((.4,.2,.3),(0.,0.,.15),(1.,0.,0.,0.),EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))


def test_container_absolute_rotated_bounds_and_one_owner_call():
    target=Transform((0.,0.,.68),(0.,0.,math.sin(math.pi/4),math.cos(math.pi/4)))
    begin,end=released_envelope_bounds(geometry(),target)
    assert begin==pytest.approx((-.1,-.2,.53)) and end==pytest.approx((.1,.2,.83))
    calls=[]
    port=NS(invalidate_verified_empty=lambda *args,**kw:calls.append((args,kw)))
    invalidate_released_region(port,'source',geometry(),target,deadline=5.)
    assert calls[0][0]==('source',) and calls[0][1]['reason']=='physical_payload_released'
    assert calls[0][1]['deadline']==5. and 'occupied' not in calls[0][1]


@pytest.mark.parametrize('success',[True,False])
def test_only_acknowledged_release_invalidates_and_preserves_physical_state(success):
    ports=object.__new__(OperationRuntimePorts)
    calls=[]
    ports.vacuum_request=lambda enabled:NS(enable=enabled)
    ports.vacuum_client=object();ports.deadline=5.
    ports.rpc=NS(call=lambda *args:NS(success=success))
    ports.node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=123)))
    target=Transform((0.,0.,.68),(0.,0.,0.,1.))
    ports.plan=NS(world_from_settled_box=target)
    ports.container=Transform((0.,0.,0.),(0.,0.,0.,1.))
    ports.geometry=geometry();ports.released=False
    ports.original_source=NS(verified_empty_sha256='a'*64)
    ports.map_port=NS(invalidate_verified_empty=lambda *args,**kw:calls.append(kw))
    assert ports.release() is success
    assert ports.released is success and len(calls)==int(success)


def test_withdrawal_requires_fresh_native_binding_not_new_epoch():
    source=OperationMapSource('scene','hull','1',1,1,1,'a'*64,'ros',1,'b'*64,verified_empty_sha256='c'*64)
    current=replace(source,map_revision=2,verified_empty_sha256='d'*64)
    identity=NS(scene_revision='scene',geometry_hash='hull',map_revision=1)
    snap=NS(scene_revision='scene',geometry_hash='hull',map_revision=2,surface_content_hash='e'*64)
    refresh=OperationMapRefresh(source,current,'e'*64)
    assert refresh.admits(identity,snap)  # permits validation, never execution
    assert not replace(refresh,current=replace(current,epoch='2')).admits(identity,snap)
    assert not refresh.admits(identity,NS(**dict(vars(snap),surface_content_hash='f'*64)))


def test_verified_empty_union_covers_nominal_and_entire_downward_slab():
    pose = Transform((0., 0., 1.2), (0., 0., 0., 1.))
    begin, end = released_envelope_bounds(geometry(), pose)
    port = NS(invalidate_verified_empty=lambda *args, **kwargs: kwargs)
    for digest, drop in (('a'*64, .029), ('', 0.)):
        result = invalidate_released_region(port, NS(verified_empty_sha256=digest), geometry(), pose,
            deadline=2., predicted_settlement_interval_m=(.024, .029))
        assert result['begin_container'] == pytest.approx((*begin[:2], begin[2]-drop))
        assert result['end_container'] == end
