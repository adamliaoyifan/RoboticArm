from luggage_msgs.srv import ClearCurrentBox, FinalizeCurrentBox, SpawnNextBox
from luggage_sim_runtime.pickup_protocol import GAZEBO


def test_gazebo_keeps_old_types_and_empty_requests():
    assert GAZEBO.spawn is SpawnNextBox
    assert GAZEBO.clear is ClearCurrentBox and GAZEBO.finalize is FinalizeCurrentBox
    for service in (GAZEBO.clear, GAZEBO.finalize):
        assert not GAZEBO.request(service, None).get_fields_and_field_types()
