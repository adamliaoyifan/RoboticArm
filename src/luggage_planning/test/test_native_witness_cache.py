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
