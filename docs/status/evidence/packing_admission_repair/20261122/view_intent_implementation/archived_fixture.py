#!/usr/bin/env python3
"""Invoke the real selector with archived pre-view evidence; never moves/writes."""
import argparse
from dataclasses import asdict
import hashlib
import importlib
import json
from pathlib import Path
import sys
import time

import numpy as np
from moveit_msgs.srv import GetPositionIK, GetPlanningScene
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo
from uld_occ_observer.srv import GetSnapshot, ReadCells, ReadSurface, ReleaseSnapshot

ROOT = Path(__file__).resolve().parent
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
DRIVER = RUN/'driver'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--installed', action='store_true')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if not args.installed:
        sys.path.insert(0, str(Path('src/luggage_gazebo').resolve()))
    from luggage_gazebo.operation_initialization import InitializationContext
    from luggage_gazebo.startup_joint_target import StartupViewJointModel
    from luggage_gazebo.startup_observation import aperture_camera_pose
    from luggage_gazebo.startup_view_intent import select_startup_intent
    from luggage_mapping.observer import ObserverConfiguration, ObserverSnapshotPort
    from luggage_planning.motion.offline_ik import JOINTS
    sys.path.insert(0, str(ROOT.parent/'preview_map_followup'))
    from replay_preview_map import ArchivedTransport

    manifest = json.loads((DRIVER/'manifest.json').read_text())
    by_file = {row['file']:row for row in manifest['records']}
    records, identities = {}, {}
    for index, service, name in ([(10, GetSnapshot, 'get_snapshot'), (12, ReadSurface, 'read_surface')]
            +[(n, ReadCells, 'read_cells') for n in range(14,32,2)]
            +[(32, ReleaseSnapshot, 'release_snapshot')]):
        request_file = DRIVER/next(k for k in by_file if k.startswith(f'{index:04d}_'))
        response_file = None if name == 'release_snapshot' else DRIVER/next(k for k in by_file if k.startswith(f'{index+1:04d}_'))
        for path in [request_file]+([response_file] if response_file else []):
            assert sha(path) == by_file[path.name]['sha256']
            identities[str(path)] = sha(path)
        records.setdefault(name, []).append((deserialize_message(request_file.read_bytes(), service.Request),
            deserialize_message(response_file.read_bytes(), service.Response) if response_file else None,
            request_file, response_file))
    launch = json.loads((RUN/'runtime/launch.json').read_text())
    config = ObserverConfiguration.load(launch['map_owner']['geometry_file'], launch['map_owner']['config_file'])
    request = records['get_snapshot'][0][0]
    transport = ArchivedTransport(records)
    port = ObserverSnapshotPort(transport, configuration=config, call=transport.call,
        max_age_ms=request.max_age_ms, static_environment=request.allow_stale)
    snapshot = port.capture(scene_revision=launch['scene_revision'], request_id='view-selector-fixture',
        expected_epoch=request.expected_epoch, expected_revision=None, deadline=time.monotonic()+30., require_latest=False)
    assert len(transport.reads) == 11 and len(transport.releases) == 1
    info_path = DRIVER/'0036_startup_view_camera_info.cdr'
    ik_path = DRIVER/'0037_startup_view_ik_request.cdr'
    scene_path = DRIVER/'0041_before_observe_uld_aperture_aim_response.cdr'
    info = deserialize_message(info_path.read_bytes(), CameraInfo)
    seed = deserialize_message(ik_path.read_bytes(), GetPositionIK.Request).ik_request.robot_state.joint_state
    scene = deserialize_message(scene_path.read_bytes(), GetPlanningScene.Response).scene
    model = StartupViewJointModel.load(RUN/'runtime', launch['model_sha256'])
    baseline = aperture_camera_pose(launch, info)
    started = time.monotonic()
    pose, hint, refinement, detail = select_startup_intent(launch=launch, policy='observed-only',
        context=InitializationContext(request.expected_epoch, snapshot), scene=scene, model=model,
        intrinsics=info, joint_names=JOINTS, measured=seed, baseline=baseline,
        deadline=started+10.)
    elapsed = time.monotonic()-started
    for path in [info_path,ik_path,scene_path,DRIVER/'manifest.json',RUN/'runtime/launch.json',
                 RUN/'runtime/robot.urdf',RUN/'runtime/robot.srdf']:
        identities[str(path)] = sha(path)
    modules = {}
    for name in ('startup_joint_target','startup_visibility','startup_view_inputs','startup_view_intent',
                 'startup_observation','operation_initialization'):
        path = Path(importlib.import_module('luggage_gazebo.'+name).__file__)
        modules[name] = dict(path=str(path), sha256=sha(path))
    previous = json.loads((ROOT.parent/'balanced_view_followup/camera_origins.json').read_text())
    endpoint = next((c for c in previous['cells'] if c['case'] == detail['selected']), None)
    matched = endpoint is not None and hint is not None and np.max(np.abs(np.array(endpoint['joints'])-hint)) <= 1e-9
    result = dict(installed=args.installed, modules=modules, inputs=identities,
        source=asdict(snapshot.source), selected=detail['selected'], detail=detail,
        hint=list(hint) if hint else None, refinement=refinement, selection_elapsed_s=elapsed,
        native_remaining_s=10.-elapsed, matches_prior_guarded_endpoint=bool(matched),
        target_position=[pose.pose.position.x,pose.pose.position.y,pose.pose.position.z],
        target_quaternion=[pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w],
        native_calls=0, physical_actions=0, map_writes=0, actual_observation_gain='not_evaluated')
    (ROOT/args.output).write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    assert elapsed < 10. and len(detail['inputs']['keys']) <= 1200
    print(json.dumps({k:v for k,v in result.items() if k not in ('detail','inputs','modules','refinement')}))


if __name__ == '__main__':
    main()
