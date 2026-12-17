"""Read-only arrival, review fencing and rollback, using the actual launch callbacks."""
import json
from uuid import uuid4

import pytest
from launch import LaunchContext
from test_g10_preview import (CHECK, DETECT, PREPARE, PickupFloorSession, ports_for, preview)
from test_pickup_profile import DEVICE, POLICY, ROI, devices, launch_pickup, simulation


def two_boxes(out):
    floor = PickupFloorSession()
    observations = []
    events = []

    def run(label, index, previous=None, fault=''):
        folder = out/label
        folder.mkdir()
        with pytest.MonkeyPatch.context() as patch:
            ports = ports_for(folder, patch, floor, index, fault)
            if label == 'old_observation':
                ports.domains = [observations[0]]
            if label == 'clock':
                ports.domains[0].header.stamp.sec += 2
            domain = ports.domains[0]
            observations.append(domain)
            try:
                verdict = preview(ports, previous)
            except (ValueError, TimeoutError) as exc:
                verdict = dict(refused=str(exc), stage=ports.stage)
            assert set(ports.calls) <= {DETECT, PREPARE, CHECK}
            events.append(dict(label=label, generation=domain.generation, domain=domain.domain_sha256,
                               calls=ports.calls, verdict=verdict))
            (out/'events.json').write_text(json.dumps(events, indent=2))
            return verdict

    one = run('first', 1)
    first = out/'first'
    two = run('second', 2, first)
    assert one['preview_status'] == two['preview_status'] == 'PLAN_READY'
    assert one['instance_id'] != two['instance_id'] and one['request_id'] != two['request_id']
    assert observations[0].domain_sha256 != observations[1].domain_sha256
    assert two['previous_request_id'] == one['request_id']
    assert one['floor_sha256'] == two['floor_sha256']
    for label, fault, reason in [('old_observation', '', 'NO_FEEDBACK'),
                                 ('digest', 'digest', 'PROFILE_OR_FLOOR_MISMATCH'),
                                 ('map', 'stale', 'POST_PLACEMENT_UPDATE_REQUIRED'),
                                 ('clock', '', 'NO_FEEDBACK'),
                                 ('unreviewed', '', 'FIRST_BOX_REVIEW_MISMATCH')]:
        if label == 'unreviewed':
            marked = out/'invalid-review'
            marked.mkdir()
            (marked/one['request_id']).symlink_to(first/one['request_id'], target_is_directory=True)
            (marked/'reviewed.json').write_text(json.dumps(dict(one, status='UNREVIEWED')))
            previous = marked
        else:
            previous = first
        row = run(label, 2, previous, fault)
        assert reason in row['refused'], row
        assert PREPARE not in events[-1]['calls'] and CHECK not in events[-1]['calls']
        assert not (out/label/'reviewed.json').exists()
    assert floor.fit_count == floor.issue_count == 1
    return events


def expand(folder, entry, policy):
    with pytest.MonkeyPatch.context() as patch:
        ctx = LaunchContext()
        cfg = ctx.launch_configurations
        cfg.update(suction_contact_model_config=str(DEVICE), operation_run_dir=str(folder/uuid4().hex))
        if policy == 'g10':
            cfg.update(pickup_policy=policy, preview_suction_file=str(POLICY))
        if entry == 'sim_world':
            consumers = simulation(ctx, patch)
        else:
            cfg.update(pickup_region_file=str(ROI))
            consumers = devices(ctx, entry, patch)
        profiles = [launch_pickup(config).as_dict() for config in consumers]
        assert len(set(p['contact_model_hash'] for p in profiles)) == 1
        assert all(p['scene'] == policy for p in profiles)
        return profiles


def rollback(folder):
    reports = []
    for entry in ('sim_world', 'hardware_pick', 'orin_mapping'):
        for initial, alternate in [('dynamic', 'g10'), ('g10', 'dynamic')]:
            before, changed, after = [expand(folder, entry, scene)
                                      for scene in (initial, alternate, initial)]
            assert before == after
            assert before[0]['source_sha256'] == changed[0]['source_sha256']
            assert before[0]['contact_model_hash'] != changed[0]['contact_model_hash']
            reports.append(dict(entry=entry, initial=initial, before=before, changed=changed, after=after))
    return reports


def test_two_boxes_and_invalid_previous_review(tmp_path):
    assert len(two_boxes(tmp_path)) == 7


def test_group_rollback(tmp_path):
    assert len(rollback(tmp_path)) == 6
