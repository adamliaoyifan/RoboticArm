"""Frozen G12 boundary controls, synthetic inputs; no simulator or actuator."""
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from luggage_gazebo.operation_pickup import ObservedPickupPreparation
from luggage_planning.joint_operation.container_observation import ContainerObservationNeed, needs_from_attempt
from luggage_planning.joint_operation.pickup_recovery import PickupRecoverySettings
from test_container_observation_recovery import attempt, need, volume


def test_frozen_complete_settings_reach_actual_transport_clients(monkeypatch):
    effects, records = [], []
    monkeypatch.setattr('luggage_gazebo.operation_pickup.ActionClient',
                        lambda *args: effects.append(args[-1]) or 'action')
    monkeypatch.delenv('ELFIN_SUCTION_INPUT_CAPTURE', raising=False)
    host = NS(record=lambda *args: records.append(args),
              create_client=lambda kind, name: effects.append(name) or 'client')
    path = Path(__file__).with_name('recovery_simulation.json')
    helper = ObservedPickupPreparation(host, path)
    assert helper.settings.max_container_view_jobs == 2
    assert helper.settings.max_extra_view_motions == 4
    assert helper.settings.total_recovery_budget_s == 1200.
    assert effects == ['/joint_operation/execute_pickup_view', '/joint_operation/continue_after_pickup_view']
    assert records == [('pickup_recovery_config.json', path.read_bytes())]


def test_omitted_and_disabled_transport_have_equal_external_effects(tmp_path, monkeypatch):
    monkeypatch.delenv('ELFIN_SUCTION_INPUT_CAPTURE', raising=False)
    def forbidden(*args):
        pytest.fail('disabled recovery created a client')
    monkeypatch.setattr('luggage_gazebo.operation_pickup.ActionClient', forbidden)
    config = tmp_path/'off.json'
    config.write_text(json.dumps(dict(schema='pickup_view_recovery_v1',
                                     max_extra_view_motions=0, max_container_view_jobs=0)))
    observations = []
    for path in (None, config):
        records = []
        helper = ObservedPickupPreparation(NS(record=lambda *args: records.append(args),
                                              create_client=forbidden), path)
        # Only the exact disabled config evidence differs, an explicit whitelist.
        assert not records or records == [('pickup_recovery_config.json', config.read_bytes())]
        observations.append((helper.view_action, helper.continuation, helper.allowance,
                             helper.container_tried, helper._pickup_dispatched))
    assert observations[0] == observations[1] == (None, None, None, set(), 0)


@pytest.mark.parametrize('count', [65536, 65537])
def test_need_key_limit_is_checked_at_real_decoder(count):
    raw = need().record()
    raw.pop('need_id')
    raw.update(dimensions_xyz=(65537, 1, 1), keys=tuple((i, 0, 0) for i in range(count)))
    if count == 65536:
        assert len(ContainerObservationNeed.create(**raw).keys) == count
    else:
        with pytest.raises(ValueError):
            ContainerObservationNeed.create(**raw)


@pytest.mark.parametrize('count', [4, 5])
def test_need_cardinality_limit_at_attempt_boundary(count):
    initial = attempt()
    initial.response.trace_json = json.dumps([['container_observation_needs', [need().record()]*count]])
    if count == 4:
        assert len(needs_from_attempt(initial)) == 4
    else:
        with pytest.raises(ValueError, match='NEED_REQUEST_MISMATCH'):
            needs_from_attempt(initial)


@pytest.mark.parametrize('field', ['request_id', 'observation_id', 'candidate_id', 'geometry_digest'])
def test_missing_need_identity_never_authorizes_motion(field):
    raw = need().record()
    raw.pop('need_id')
    raw[field] = ''
    with pytest.raises(ValueError):
        ContainerObservationNeed.create(**raw)


@pytest.mark.parametrize('progress', [dict(observed_revision=1, last_integrated_stamp_ns=20),
                                    dict(observed_revision=2, last_integrated_stamp_ns=10)])
def test_both_sensor_progress_fields_must_advance(progress):
    assert need().gain(volume(), volume((1, 1, 1, 1), **progress)) == 0


@pytest.mark.parametrize('change', [dict(max_extra_view_motions=3),
                                   dict(total_recovery_budget_s=0),
                                   dict(max_container_view_jobs=3)])
def test_invalid_shared_configuration_refuses(change):
    record = json.loads(Path(__file__).with_name('recovery_simulation.json').read_text())
    record.update(change)
    with pytest.raises(ValueError):
        PickupRecoverySettings.from_record(record)
