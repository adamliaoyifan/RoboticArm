"""Shared return runtime refuses expired work before any map or motion call."""
from types import SimpleNamespace
import pytest
from luggage_planning.joint_operation.return_observation import return_to_pick_observation


@pytest.mark.parametrize('now', [10., 11.])
def test_expired_box_deadline_never_reads_map_or_moves(now):
    # Missing ports intentionally make any side effect fail the test.
    ports = SimpleNamespace(deadline=10., clock=lambda: now)
    with pytest.raises(TimeoutError, match='BOX_EXECUTION_BUDGET_EXHAUSTED'):
        return_to_pick_observation(ports, None)


@pytest.mark.parametrize('blocker', ['placed', 'occupancy'])
def test_return_has_no_bypass_when_map_or_placed_cargo_blocks_it(monkeypatch, blocker):
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from rclpy.serialization import serialize_message
    from luggage_planning.joint_operation import return_observation as runtime

    live = PlanningScene()
    placed = 'joint-operation-placed:prior-plan'
    column = runtime.COLUMN_PREFIX+'test'
    live.world.collision_objects = [CollisionObject(id=name) for name in ('uld', placed)]
    private = PlanningScene()
    private.world.collision_objects = [CollisionObject(id=column)]
    def snapshot(surface, baseline, model, transform, **options):
        assert surface == 'latest' and baseline is live and options['volume'] == 'measured'
        return SimpleNamespace(scene_cdr=serialize_message(private))
    monkeypatch.setattr(runtime, 'build_private_snapshot', snapshot)
    calls = []
    def apply(request, name):
        calls.append(name)
        assert [o.id for o in request.scene.world.collision_objects] == [column]
        live.world.collision_objects.extend(request.scene.world.collision_objects)
        return SimpleNamespace(success=True)
    def observe(name, **kwargs):
        calls.append(name)
        assert {o.id for o in live.world.collision_objects} == {'uld', placed, column}
        raise RuntimeError('blocked by '+blocker)
    ports = runtime.ReturnObservationPorts(
        SimpleNamespace(validity=lambda **kwargs: SimpleNamespace(epoch=4)),
        SimpleNamespace(capture=lambda **kwargs: SimpleNamespace(surface='latest', volume='measured')),
        lambda name: SimpleNamespace(scene=live), apply, observe, 'scene', 'model', None, {}, 'pickup')
    with pytest.raises(RuntimeError, match='blocked by '+blocker):
        return_to_pick_observation(ports, None, pickup_present=False)
    assert calls == ['return_view_apply_o', 'pickup']
