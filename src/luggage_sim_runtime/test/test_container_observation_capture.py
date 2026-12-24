"""Persist guarded failure inputs before propagating a motion refusal."""
import json
from types import SimpleNamespace as NS
import pytest
from luggage_sim_runtime import operation_container_observation as adapter
from test_container_observation_guard import inputs


@pytest.mark.parametrize('failure', [False, True])
def test_transport_records_need_allowance_and_motion_failure(monkeypatch, failure):
    detection, domain = inputs()
    records, goals = [], []
    def motion(pose, **kwargs):
        goals.append((pose, kwargs))
        if failure:
            raise RuntimeError('GUARD_REFUSED')
    host = NS(launch={'resolved': {'observe_pose_name': 'pickup'}},
              pickup_task_id='task', prepick_safe_empty=True, observe_pose=motion,
              record=lambda name, data: records.append((name, json.loads(data))))
    allowance = NS(deadline=50., used=2, limit=4)
    snapshot = NS(source=NS(epoch='1'))
    need = NS(record=lambda: {'need_id': 'need', 'keys': [[0, 0, 0]]})
    class Recovery:
        def __init__(self, ports, *args, **kwargs):
            self.ports = ports
        def run(self, initial, **kwargs):
            self.ports.view(need, snapshot, ((0, 0, 0),), allowance.deadline)
            self.ports.return_pick(allowance.deadline)
            return initial
    monkeypatch.setattr(adapter, 'ContainerObservationRecovery', Recovery)
    preparation = NS(host=host, container_tried=set())
    initial = NS(detection=detection, domain=domain)
    if failure:
        with pytest.raises(RuntimeError, match='GUARD_REFUSED'):
            adapter.recover_container(preparation, initial, allowance, 2, task_mode='empty')
    else:
        assert adapter.recover_container(preparation, initial, allowance, 2, task_mode='empty') is initial
    assert records[0][1]['need']['need_id'] == 'need'
    assert records[0][1]['target_keys'] == [[0, 0, 0]]
    final = records[-1][1]
    assert final['outcome'] == ('failed' if failure else 'completed')
    assert final['deadline'] == 50. and final['reserved_motions'] == 2
    assert all(g[1]['protect_unknown_interior'] and g[1]['extra_collision_objects'] for g in goals)
    assert len(goals) == (1 if failure else 2)
    if failure:
        assert final['error'] == 'RuntimeError:GUARD_REFUSED'
