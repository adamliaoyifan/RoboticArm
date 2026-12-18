import pytest
from luggage_msgs.srv import ClearCurrentBox, FinalizeCurrentBox, SpawnNextBox
from luggage_sim_runtime.pickup_protocol import GAZEBO, NEWTON


def test_gazebo_keeps_old_types_and_empty_requests():
    assert GAZEBO.spawn is SpawnNextBox
    assert GAZEBO.clear is ClearCurrentBox and GAZEBO.finalize is FinalizeCurrentBox
    for service in (GAZEBO.clear, GAZEBO.finalize):
        assert not GAZEBO.request(service, None).get_fields_and_field_types()


@pytest.mark.parametrize("service", [NEWTON.clear, NEWTON.finalize])
def test_request_binds_spawn_and_checks_ack(service):
    spawned = NEWTON.spawn.Response(success=True, model_name="first", generation=1)
    with pytest.raises(RuntimeError):
        NEWTON.receipt(spawned)
    spawned.box.id = "first"
    identity = NEWTON.receipt(spawned)
    spawned.model_name = "second"
    spawned.generation = 3
    req = NEWTON.request(service, identity)
    assert (req.model_name, req.expected_generation) == ("first", 1)
    with pytest.raises(RuntimeError):
        NEWTON.request(service, None)
    for reply in (None, service.Response(), service.Response(success=True, model_name="second", generation=3)):
        with pytest.raises(RuntimeError):
            NEWTON.verify(reply, identity)
    NEWTON.verify(service.Response(success=True, model_name="first", generation=1), identity)
