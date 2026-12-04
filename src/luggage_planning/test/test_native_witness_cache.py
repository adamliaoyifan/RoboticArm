import threading
from concurrent.futures import ThreadPoolExecutor
import time
import pytest
from luggage_planning.joint_operation.native_witness_cache import NativeWitnessCache, geometric_request_key


def run(cache, key, call, **kwargs):
    return cache.run(key, call, deadline=time.monotonic()+10., cancelled=lambda:False, **kwargs)


def test_exact_hit_eviction_and_failure_are_not_authorization():
    cache=NativeWitnessCache(max_bytes=8)
    assert run(cache,b'one',lambda:(b'a',b'b'))[1]=='call'
    assert run(cache,b'one',lambda:pytest.fail('duplicate'))[1]=='hit'
    run(cache,b'two',lambda:(b'c',b'd'))
    assert cache.bytes==5 and len(cache.entries)==1
    assert run(cache,b'one',lambda:(b'a',b'b'))[1]=='call'
    with pytest.raises(ValueError):run(cache,b'bad',lambda:(_ for _ in ()).throw(ValueError('timeout')))
    assert run(cache,b'bad',lambda:(b'x',b'y'))[1]=='call'


def test_running_duplicates_coalesce_and_different_inputs_do_not_overlap():
    cache=NativeWitnessCache(); started=threading.Event(); release=threading.Event()
    def call():
        started.set(); assert release.wait(2.); return b'original-request',b'original-response'
    with ThreadPoolExecutor(2) as pool:
        first=pool.submit(run,cache,b'key',call)
        assert started.wait(2.)
        with pytest.raises(RuntimeError,match='BUSY'):run(cache,b'other',call)
        # The joining call is synchronized by the cache counter, no timing sleep.
        waiting=threading.Event()
        old_wait=cache.pending.ready.wait
        def joined(timeout=None):
            waiting.set(); return old_wait(timeout)
        cache.pending.ready.wait=joined
        second=pool.submit(run,cache,b'key',lambda:pytest.fail('duplicate'))
        assert waiting.wait(2.)
        release.set()
        assert first.result()[0]==second.result()[0]
    assert cache.calls==1 and cache.coalesced==1


def test_all_native_collision_inputs_remain_in_key():
    import copy
    from luggage_msgs.srv import ValidateRouteV2
    from moveit_msgs.msg import PlanningScene, CollisionObject
    request=ValidateRouteV2.Request(load_state_scenes=[PlanningScene()],budget_s=5.)
    key=geometric_request_key(request,'model')
    changed=copy.deepcopy(request);changed.budget_s=10.
    changed.load_state_scenes[0].robot_state.joint_state.position=[.3]
    assert geometric_request_key(changed,'model')==key
    changed.load_state_scenes[0].world.collision_objects=[CollisionObject(id='obstacle')]
    assert geometric_request_key(changed,'model')!=key
    assert geometric_request_key(request,'different-model')!=key
    changed=copy.deepcopy(request);changed.max_sample_step_m=.001
    assert geometric_request_key(changed,'model')!=key


@pytest.mark.parametrize('frame',('world','elfin_link_3'))
def test_seed_normalization_requires_world_objects_and_preserves_request(frame):
    import copy
    from luggage_msgs.srv import ValidateRouteV2
    from moveit_msgs.msg import PlanningScene, CollisionObject
    scene=PlanningScene()
    obstacle=CollisionObject(id='obstacle');obstacle.header.frame_id=frame
    scene.world.collision_objects=[obstacle]
    scene.robot_state.joint_state.position=[.2]*6
    request=ValidateRouteV2.Request(load_state_scenes=[scene],budget_s=5.)
    original=copy.deepcopy(request)
    key=geometric_request_key(request,'model')
    assert request==original
    changed=copy.deepcopy(request)
    changed.load_state_scenes[0].robot_state.joint_state.position=[.3]*6
    assert (geometric_request_key(changed,'model')==key)==(frame=='world')


@pytest.mark.parametrize('late_error',(False,True))
def test_timed_out_native_future_is_retained_as_evidence_only(late_error):
    from concurrent.futures import Future
    from types import SimpleNamespace
    from luggage_msgs.srv import ValidateRouteV2
    from luggage_planning.joint_operation.revalidation import NativeOperationRevalidationPort
    port=object.__new__(NativeOperationRevalidationPort)
    future=Future();records=[];cancelled=[False]
    port.inflight=None;port._late_pending=False;port._transport_uncertain=False
    port.recorder=lambda name,data:records.append(name)
    def send(request):
        cancelled[0]=True
        return future
    port.client=SimpleNamespace(call_async=send)
    cache=NativeWitnessCache()
    with pytest.raises(RuntimeError,match='CANCELLED_OR_DEADLINE'):
        run(cache,b'key',lambda:port._calculate(ValidateRouteV2.Request(),
            deadline=time.monotonic()+5.,cancelled=lambda:cancelled[0]))
    assert port.unresolved() and not cache.entries
    assert not port.reconcile_late()
    with pytest.raises(RuntimeError,match='BACKEND_BUSY'):
        port._calculate(ValidateRouteV2.Request(),deadline=time.monotonic()+5.,cancelled=lambda:False)
    if late_error:future.set_exception(RuntimeError('transport failed'))
    else:future.set_result(ValidateRouteV2.Response())
    assert port.reconcile_late() and not port.unresolved()
    assert records==['request','native_late_error.json' if late_error else 'native_late_response']
    assert port.reconcile_late() and len(records)==2 and not cache.entries
