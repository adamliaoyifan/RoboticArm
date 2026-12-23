"""Audit installed environment runs using the same identities as the native plan."""
import json
import math

import numpy as np

from luggage_newton.step_trace import iter_steps
from check_drop import floor_geometry, settlement
from resource_probe import stream


def lidar_profile(world):
    """Derive actual modes from the publisher's receipts, never from requested flags."""
    profiles = {(r.get('ray_timing'), r.get('geometry_precision'))
                for r in stream(world/'lidar_frames.jsonl') if r['kind'] == 'frame'}
    timing, precision = next(iter(profiles)) if len(profiles) == 1 else (None, None)
    return dict(ray_timing=timing, geometry_precision=precision)


def check_scans(world, manifest, epoch):
    required = dict(ray_timing='per_ray', geometry_precision='double')
    if (any(manifest.get(k) != v for k, v in required.items())
            or lidar_profile(world) != required):
        raise ValueError('LIDAR_PROFILE')
    previous = count = empty = 0
    for r in stream(world/'lidar_frames.jsonl'):
        if r['kind'] != 'frame':
            continue
        # The publisher computes stamp extrema on finite returns only. During
        # a return motion a complete scan can miss the entire scene.
        hits, dense, misses = r['n_hits'], r['n_dense'], r['n_inf']
        low, high = r['stamp_min_ns'], r['stamp_max_ns']
        start, end = r['t0_ns'], r['header_ns']
        if (r['epoch'] != epoch or r['frame_seq'] != count or start >= end
                or (count and start != previous) or end <= previous
                or r['motion']['gap_ns'] or r['motion']['casts_clamped']
                or not all(type(x) is int and x >= 0 for x in (hits, dense, misses))
                or not dense or hits + misses != dense or not r['wire_sha256']):
            raise ValueError(f'LIDAR_FRAME:{count}')
        if hits == 0:
            if low is not None or high is not None:
                raise ValueError(f'LIDAR_EMPTY_STAMPS:{count}')
            empty += 1
        elif (low is None or high is None or not start <= low <= high <= end
              or (hits == 1) != (low == high)):
            raise ValueError(f'LIDAR_STAMPS:{count}')
        previous = end
        count += 1
    if empty == count:
        raise ValueError('LIDAR_NO_RETURNS')
    return dict(**required, frames=count, empty_frames=empty, frames_with_returns=count-empty)


def check_switch(row, event, held, base):
    from luggage_newton.vacuum import FRAME, check_switch as verify, tool
    switch = event['switch']
    if (switch['operation'] != ('release' if held else 'attach')
            or switch['sim_ns'] != row['sim_ns'] or switch['epoch'] != row['epoch']
            or (not held and (row['contacts'] <= 0 or event['gate'] != 'ok'))):
        raise ValueError(f"VACUUM_BINDING:{row['seq']}")
    verify(row, tool(base, row['base_fk'][FRAME], row['tcp_velocity']), switch)


def audit_states(rows, events, geometry, epoch, dt, count, steps, base):
    """Stream steps once. Keep only each released body's 13 values and floor count."""
    if len(events) != 2 * count:
        raise ValueError('MISSING_VACUUM')
    switches = [e['seq'] for e in events]
    if switches != sorted(set(switches)) or not 0 < switches[0] < switches[-1] < steps:
        raise ValueError('VACUUM_ORDER')
    tail = 1 + math.ceil(2_000_000_000 / dt)
    released = [[] for _ in range(count)]
    contacts = [[] for _ in range(count)]
    minima = [math.inf] * count
    handoff = [None] * count
    i = seq = 0
    for seq, row in enumerate(rows, 1):
        if row['seq'] != seq or row['epoch'] != epoch or row['sim_ns'] != seq * dt:
            raise ValueError(f'STEP_SEQUENCE:{seq}')
        generation = row['arrival']['generation']
        if generation == 2*i + 3 and i+1 < count:
            if len(released[i]) < tail:
                raise ValueError(f'SHORT_SETTLEMENT:{seq}')
            handoff[i] = len(released[i])
            i += 1
        if (generation != 2*i+1 or row['arrival']['model_name'] != f'carryon_{epoch}_{generation}'
                or len(row['floor_contacts']) != count):
            raise ValueError(f'CARGO_IDENTITY:{seq}')
        attach, release = switches[2*i:2*i+2]
        held = attach < seq <= release
        phase = 'HELD' if held else ('PICKUP' if seq <= attach else 'RELEASED')
        if row['phase'] != phase or row['mask'] != ('held' if held else 'empty'):
            raise ValueError(f'CARGO_PHASE:{seq}')
        if seq in (attach, release):
            check_switch(row, events[2*i+int(held)], held, base)
        if held:
            gaps = [row['payload_clearance']['gap_m']]
            if i:
                gaps.append(row['placed_clearance']['gap_m'])
            if (row['contacts'] or row['floor_contacts'][i]
                    or not all(math.isfinite(g) and g > 0 for g in gaps)):
                raise ValueError(f'HELD_CONTACT:{seq}')
            minima[i] = min(minima[i], *gaps)
        bodies = row['bodies'] if count > 1 else [row['pose'] + row['twist']]
        if len(bodies) != count or bodies[i] != row['pose'] + row['twist']:
            raise ValueError(f'BODY_BINDING:{seq}')
        for j in range(i + int(seq > release)):
            released[j].append(bodies[j])
            contacts[j].append(row['floor_contacts'][j])
    if seq != steps or i+1 != count or not all(map(math.isfinite, minima)):
        raise ValueError('INCOMPLETE_EXECUTION')
    results = []
    for j, states in enumerate(released):
        stable = settlement(states, contacts[j], geometry, tail)
        boundary = handoff[j]
        if boundary is not None:
            settlement(states[:boundary], contacts[j][:boundary], geometry, tail)
            shift = np.asarray(states)[boundary:, :3] - states[boundary-1][:3]
            xy = float(np.linalg.norm(shift[:, :2], axis=1).max())
            z = float(abs(shift[:, 2]).max())
            if max(xy, z) > .01:
                raise ValueError(f'PLACED_DRIFT:{j+1}')
            stable.update(horizontal_drift_m=xy, vertical_drift_m=z)
        results.append(dict(minimum_held_clearance_m=minima[j], settlement=stable,
                            final_pose_container_xyz_xyzw=states[-1][:7]))
    return results


def execution(world, manifest):
    hello = json.loads((world/'hello.json').read_bytes())
    from pathlib import Path
    from luggage_newton.assets import CARGO_MESH, require_release
    from research.newton_scene.motion_replay import model_inputs
    cargo, = (Path(p) for p in hello['loaded'] if p.endswith('/'+CARGO_MESH))
    assets = cargo.parents[2]
    require_release(assets, manifest['newton_assets_sha256'])
    _, model = model_inputs(assets)
    frames = model['frames']
    base = np.linalg.inv(frames['container_link']) @ frames['elfin_base_link']
    return audit_states(iter_steps(world), list(stream(world/'vacuum.jsonl')),
                        floor_geometry(hello), hello['epoch'], hello['dt_ns'],
                        manifest['box_count'], manifest['steps'], base)


def _check_observation_attempt(path, response):
    from dataclasses import asdict
    from action_msgs.msg import GoalStatus
    from moveit_msgs.msg import MoveItErrorCodes
    from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
    from luggage_planning.joint_operation.trajectory_quality import (
        OBSERVATION_RETURN_QUALITY_LIMITS, validate_and_measure_trajectory_quality)

    if not path.name.endswith('_observation_planning_attempt.json.cdr'):
        raise ValueError('MISSING_OBSERVATION_ATTEMPT')
    attempt = json.loads(path.read_bytes())
    if not isinstance(attempt, dict):
        raise ValueError('INVALID_OBSERVATION_ATTEMPT')
    if 'trajectory_quality' not in attempt:
        return  # Historical attempts predate the quality gate.

    plan = response.result
    executed = plan.executed_trajectory
    planned = plan.planned_trajectory
    quality = validate_and_measure_trajectory_quality(
        planned.joint_trajectory, canonical_joints=OPERATION_JOINTS,
        limits=OBSERVATION_RETURN_QUALITY_LIMITS)
    # Compare JSON types too. Python dict equality treats true and 1 as equal.
    recorded = json.dumps(attempt['trajectory_quality'], sort_keys=True)
    expected = json.dumps(asdict(quality), sort_keys=True)
    if (attempt.get('status') != response.status or response.status != GoalStatus.STATUS_SUCCEEDED
            or attempt.get('error_code') != plan.error_code.val or plan.error_code.val != MoveItErrorCodes.SUCCESS
            or attempt.get('joint_points_executed') != 0 or attempt.get('multi_dof_points_executed') != 0
            or executed.joint_trajectory.points or executed.multi_dof_joint_trajectory.points
            or planned.multi_dof_joint_trajectory.points or not quality.accepted or recorded != expected):
        raise ValueError('OBSERVATION_TRAJECTORY_QUALITY_MISMATCH')


def checked_paths(world, manifest, audit):
    """Check each view dispatch against its MoveGroup result and preflight record."""
    from moveit_msgs.action import ExecuteTrajectory, MoveGroup
    from rclpy.serialization import deserialize_message
    driver = world/'operation/driver'
    log = json.loads((driver/'manifest.json').read_bytes())
    records = [r['file'] for r in log['records']]
    guards = {}
    views = []
    for idx, name in enumerate(records):
        if name.endswith('_uld_path.json.cdr'):
            guards[idx] = json.loads((driver/name).read_bytes())
        if name.endswith('_dispatch_goal.cdr') and '_observe_' in name:
            entry = guards.get(idx-1, {})
            if (idx < 3 or not entry.get('passed') or not name.endswith('_'+entry['name']+'_dispatch_goal.cdr')
                    or not records[idx-3].endswith('_'+entry['name']+'_result.cdr')):
                raise ValueError('MISSING_OBSERVATION_CHECK')
            response = deserialize_message((driver/records[idx-3]).read_bytes(),
                                           MoveGroup.Impl.GetResultService.Response)
            _check_observation_attempt(driver/records[idx-2], response)
            plan = response.result
            goal = deserialize_message((driver/name).read_bytes(), ExecuteTrajectory.Goal)
            if plan.planned_trajectory != goal.trajectory or not goal.trajectory.joint_trajectory.points:
                raise ValueError('OBSERVATION_TRAJECTORY_MISMATCH')
            views.append(entry)
    for cycle, box in zip(log['cycles'], audit.get('boxes', [audit]), strict=True):
        idx = records.index(cycle['execute_records'][0])
        legs = [guards.get(n, {}) for n in range(idx-6, idx)]
        if [g.get('name') for g in legs if g.get('passed')] != box['legs']:
            raise ValueError('MISSING_LEG_CHECK')
    if not views or any(g['samples'] < 2 or not g['closest']['gap_m'] > 0
                        for g in guards.values() if g['passed']):
        raise ValueError('INVALID_ULD_CHECK')
    surveyed = sum(name.endswith('_entry_survey_integrated_receipt.cdr') for name in records)
    if manifest.get('survey_sha256') and not surveyed:
        raise ValueError('MISSING_SURVEY')
    return dict(survey_receipts=surveyed, views=len(views), checked=len(guards),
                refused=sum(not g['passed'] for g in guards.values()),
                minimum_gap_m=min(g['closest']['gap_m'] for g in guards.values() if g['passed']),
                check_wall_s=sum(g['elapsed_s'] for g in guards.values()))
