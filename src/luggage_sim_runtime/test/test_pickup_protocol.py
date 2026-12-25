import pytest
from luggage_msgs.msg import DetectedLuggage
from luggage_msgs.srv import FinalizeCurrentBoxV2, SpawnNextBoxV2
from luggage_sim_runtime.driver_command import client_command, newton_driver_command
from luggage_sim_runtime.pickup_protocol import JOINT_PROTOCOLS


MUJOCO = JOINT_PROTOCOLS['mujoco']


def test_driver_commands_default_to_observed_mujoco():
    assert set(JOINT_PROTOCOLS) == {'mujoco'}
    for command in (client_command('/run', '/driver'), newton_driver_command('/run', start=False)):
        assert command[command.index('--sim-engine') + 1] == 'mujoco'
        assert command[command.index('--map-initialization') + 1] == 'observed-only'
        assert '--start' not in command


@pytest.mark.parametrize('engine', ['gazebo', 'newton', 'isaaclab', 'other', None])
def test_driver_commands_refuse_other_engines(engine):
    with pytest.raises(ValueError, match='UNKNOWN_SIMULATION_ENGINE'):
        client_command('/run', '/driver', engine=engine)
    with pytest.raises(ValueError, match='UNKNOWN_SIMULATION_ENGINE'):
        newton_driver_command('/run', engine=engine, start=True)


def bind_mujoco_pickup(host):
    host.args.sim_engine = 'mujoco'
    host.pickup_protocol = MUJOCO


def mujoco_spawn(index):
    # Both spawn and vacating the previous box advance the generation.
    generation = 2 * index - 1
    model = f'carryon_1_{generation}'
    return SpawnNextBoxV2.Response(success=True, model_name=model, generation=generation,
                                   box=DetectedLuggage(id=model))


def mujoco_pickup_call(index, client, request):
    spawned = mujoco_spawn(index)
    if client == 'spawn':
        assert isinstance(request, SpawnNextBoxV2.Request)
        return spawned
    assert client == 'finalize'
    assert isinstance(request, FinalizeCurrentBoxV2.Request)
    assert (request.model_name, request.expected_generation) == (spawned.model_name, spawned.generation)
    return FinalizeCurrentBoxV2.Response(success=True, model_name=spawned.model_name,
                                         generation=spawned.generation)


def record_mujoco_spawn(host):
    """Supply the receipt when a test replaces run_observed_cycle."""
    spawned = mujoco_spawn(host.current_arrival_index)
    host.cycles[-1]['pickup_identity'] = host.pickup_protocol.receipt(spawned)


@pytest.mark.parametrize("service", [MUJOCO.clear, MUJOCO.finalize])
def test_request_binds_spawn_and_checks_ack(service):
    spawned = MUJOCO.spawn.Response(success=True, model_name="first", generation=1)
    with pytest.raises(RuntimeError):
        MUJOCO.receipt(spawned)
    spawned.box.id = "first"
    identity = MUJOCO.receipt(spawned)
    spawned.model_name = "second"
    spawned.generation = 3
    req = MUJOCO.request(service, identity)
    assert (req.model_name, req.expected_generation) == ("first", 1)
    for missing in (None, {}, dict(model_name='first'), dict(expected_generation=1)):
        with pytest.raises(RuntimeError):
            MUJOCO.request(service, missing)
    for reply in (None, service.Response(success=False, model_name="first", generation=1),
                  service.Response(success=True, model_name="first", generation=3),
                  service.Response(success=True, model_name="second", generation=1)):
        with pytest.raises(RuntimeError):
            MUJOCO.verify(reply, identity)
    MUJOCO.verify(service.Response(success=True, model_name="first", generation=1), identity)


@pytest.mark.parametrize('generation', [0, 2**31])
def test_invalid_spawn_generation_cannot_authorize_mutation(generation):
    spawned = mujoco_spawn(1)
    spawned.generation = generation
    with pytest.raises(RuntimeError):
        MUJOCO.receipt(spawned)
