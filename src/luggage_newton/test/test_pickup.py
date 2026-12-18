import json
from types import SimpleNamespace

import pytest
from luggage_msgs.msg import DetectedLuggage
from luggage_msgs.srv import (
    ClearCurrentBoxV2, FinalizeCurrentBoxV2, GetCurrentBox, SpawnNextBoxV2, SyncPickupBox,
)
from luggage_newton.entity import Cargo, Phase
from luggage_newton.pickup import PickupServices


def setup(epoch=57, commit=None, eval_surface=None):
    handlers, topics, operations = {}, {}, []
    node = SimpleNamespace(
        create_service=lambda srv, name, fn: handlers.update({name.split("/")[-1]: (srv, fn)}),
        create_publisher=lambda msg, name, qos: SimpleNamespace(
            publish=lambda data: topics.update({name: json.loads(data.data)})))
    server = PickupServices(node, Cargo(epoch), commit or (lambda *args: operations.append(args)),
                            lambda a: DetectedLuggage(id=a.model_name), eval_surface=eval_surface)
    return server, handlers, topics, operations


def spawn(server):
    return server.spawn(SpawnNextBoxV2.Request(), SpawnNextBoxV2.Response())


def test_legacy_mutations_not_advertised_and_no_truth_on_public_topic():
    server, handlers, topics, _ = setup()
    assert set(handlers) == {"spawn_next_box_v2", "finalize_current_box_v2", "clear_current_box_v2",
                             "get_current_box", "sync_detected_pickup_box"}
    box = spawn(server)
    assert box.success and not spawn(server).success
    assert topics["/luggage/current_box"] == dict(schema=2, id=box.model_name, generation=1)
    query = server.get(GetCurrentBox.Request(), GetCurrentBox.Response())
    assert query.success and query.box.id == box.model_name == query.model_name
    assert query.generation == box.generation and query.mass_kg == 8
    req = SyncPickupBox.Request(expected_generation=1)
    req.box.height_valid = True
    req.box.header.stamp.sec = 4
    req.box.width, req.box.depth, req.box.height = .51, .39, .24
    req.box.height_source = 3
    assert not server.sync(req, SyncPickupBox.Response()).success
    req.box.height_source = 1
    assert server.sync(req, SyncPickupBox.Response()).success
    assert topics["/luggage/current_box"]["measured"]["height"] == .24
    assert not server.finalize(FinalizeCurrentBoxV2.Request(
        model_name=box.model_name, expected_generation=1), FinalizeCurrentBoxV2.Response()).success


@pytest.mark.parametrize("operation,srv", [("clear", ClearCurrentBoxV2), ("finalize", FinalizeCurrentBoxV2)])
def test_replay_wrong_name_generation_world_and_phase(operation, srv):
    server, _, topics, operations = setup()
    call = getattr(server, operation)
    def act(name, generation):
        return call(srv.Request(model_name=name, expected_generation=generation), srv.Response())
    old = spawn(server)
    if operation == "finalize":
        server.cargo.phase = Phase.RELEASED
    result = act(old.model_name, old.generation)
    assert result.success and (result.model_name, result.generation) == (old.model_name, 1)
    assert not act(old.model_name, 1).success
    fresh = spawn(server)
    if operation == "finalize":
        server.cargo.phase = Phase.RELEASED
    before = dict(topics)
    for name, gen in [(old.model_name, 1), (fresh.model_name, 1), (old.model_name, 3),
                      ("carryon_999_3", 3), ("", 0), (fresh.model_name, 2**63)]:
        assert not act(name, gen).success
    assert topics == before and len(operations) == 3
    assert act(fresh.model_name, 3).success
    assert len(server.cargo.bodies) == (2 if operation == "finalize" else 0)


def test_lost_physical_ack_is_terminal_without_public_commit():
    def fail(*args):
        raise ConnectionError("lost receipt")
    server, _, topics, _ = setup(commit=fail)
    with pytest.raises(ConnectionError):
        spawn(server)
    assert not server.cargo.bodies and topics["/luggage/current_box"]["id"] == ""


def test_clear_before_first_physics_step_keeps_identity():
    def commit(operation, *_):
        if operation == "clear":
            return "pickup has no physical sample"

    server, _, topics, _ = setup(commit=commit)
    box = spawn(server)
    before = dict(topics)
    request = ClearCurrentBoxV2.Request(model_name=box.model_name, expected_generation=1)
    response = server.clear(request, ClearCurrentBoxV2.Response())
    assert not response.success and "physical sample" in response.message
    assert server.cargo.current.model_name == box.model_name and topics == before


def test_collision_dimensions_only_on_explicit_eval_spawn():
    from luggage_perception.declared_size import TOPIC
    normal, _, topics, _ = setup()
    assert spawn(normal).success and TOPIC not in topics
    surface = SimpleNamespace(points=[[-.275, -.2, -.125], [.275, .2, .125]])
    server, _, topics, _ = setup(eval_surface=surface)
    assert TOPIC not in topics
    box = spawn(server)
    assert topics[TOPIC] == dict(catalog_id=box.model_name, generation=1,
                                 command_size=[.55, .4, .25], height_anchor="measured_support")
    assert topics['/luggage/current_box'] == dict(schema=2, id=box.model_name, generation=1)
    with pytest.raises(ValueError, match='INVALID_NEWTON_COLLISION_EXTENTS'):
        setup(eval_surface=SimpleNamespace(points=[[0., 0., 0.], [1., 1., 0.]]))
