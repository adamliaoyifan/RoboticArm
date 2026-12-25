#!/usr/bin/python3
"""Synthetic joint-stamped LiDAR and RGB-D, replayed by Humble in isolated worlds."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from luggage_perception.pickup_window import Request
from luggage_planning.motion.offline_ik import load_urdf

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from research.packing_newton.cases.archive import canonical, digest
from research.packing_newton.sensors.handoff import read_fixture, read_worlds
from research.packing_newton.sensors.observer.capture import prepare, capture
from research.packing_newton.sensors.wrist import (
    DEPTH, LIDAR, Exposure, Intrinsics, RGBD, LidarFrame, render_lidar, render_rgbd, validate_scan,
)
from research.packing_newton.sensors.wrist.measurement import pickup_receipt


class MountedSensors:
    """The same six-joint order and base-relative FK interface as P12 S20."""
    def __init__(self, scene):
        path = ROOT / 'research/packing_newton/fixtures/scene_tf_c2.yaml'
        if digest(path.read_bytes()) != scene['sha256']:
            raise ValueError('WRIST_SCENE_MISMATCH')
        self.urdf = load_urdf(scene_tf_config=str(path))
        self.paths = {name: self.urdf.path_to(name) for name in (LIDAR, DEPTH)}
        if not all(self.paths.values()):
            raise ValueError('SENSOR_MOUNT_MISSING')
        self.world_from_base = self.urdf.tcp([0.] * 6, self.urdf.path_to('elfin_base_link'))
        self.base_from_world = np.linalg.inv(self.world_from_base)
        source = scene['world_from_container']
        world_from_container = np.eye(4)
        world_from_container[:3, :3] = Rotation.from_quat(source['quaternion_xyzw']).as_matrix()
        world_from_container[:3, 3] = source['translation']
        self.container_from_base = np.linalg.inv(world_from_container) @ self.world_from_base
        self.platform = yaml.safe_load(path.read_text())['pickup_platform']

    def fk(self, joints_rad):
        if any(not lo <= q <= hi for q, (lo, hi) in zip(joints_rad, self.urdf.joint_limits(), strict=True)):
            raise ValueError('WRIST_JOINT_OUT_OF_RANGE')
        return {name: self.base_from_world @ self.urdf.tcp(joints_rad, path)
                for name, path in self.paths.items()}


def observe_map(context, frames, world_dir):
    validate_scan(frames)
    snapshots = tuple(capture(context, frames, world_dir))
    for tick, (frame, snapshot) in enumerate(zip(frames, snapshots, strict=True), 1):
        source = snapshot.source
        if (source.last_integrated_stamp_ns != frame.stamp_ns or source.observed_revision != tick
                or source.epoch != '1' or snapshot.volume.cargo_geometry_json):
            raise ValueError('WRIST_MAP_IDENTITY_MISMATCH')
    return snapshots


def pickup_frames(model, request, map_generation, sample, dimensions):
    platform = model.platform
    center = np.asarray(platform['translation'], float)
    center[2] += platform['size'][2] / 2
    body = center + [0., 0., (platform['size'][2] + dimensions[2]) / 2]
    surfaces = [([*center, 0., 0., 0., 1.], platform['size'], [110, 112, 116]),
                ([*body, 0., 0., 0., 1.], dimensions, [64, 118, 152])]
    for stamp in sample['stamps_ns']:
        exp = Exposure(request.request_id, map_generation, stamp, stamp, sample['joints_rad'], DEPTH)
        yield render_rgbd(exp, model, model.world_from_base, surfaces)


def check_pickup(model, action, sample, dimensions, out):
    request = Request(action, 'incoming-' + action, 1, 0, 30.)
    started = perf_counter()
    frames = tuple(pickup_frames(model, request, 1, sample, dimensions))
    log = [dict(exposure=asdict(f.exposure), rgb_stamp_ns=f.rgb_stamp_ns,
                world_from_depth=f.exposure.transform(model, model.world_from_base, DEPTH).tolist())
           for f in frames]
    path = out / 'pickup.npz'
    np.savez_compressed(path, rgb=np.stack([f.rgb for f in frames]),
                        depth_mm=np.stack([f.depth_mm for f in frames]))
    (out / 'pickup.json').write_bytes(canonical(dict(request=asdict(request), frames=log,
        camera=asdict(frames[0].camera), sha256=digest(path.read_bytes()))))
    options = dict(map_generation=1, model=model, world_from_base=model.world_from_base)
    receipt = pickup_receipt(frames, request, **options)
    elapsed = perf_counter() - started
    restored = json.loads((out / 'pickup.json').read_bytes())
    if digest(path.read_bytes()) != restored['sha256']:
        raise ValueError('PICKUP_FRAME_DIGEST')
    with np.load(path, allow_pickle=False) as arrays:
        replay = tuple(RGBD(Exposure(**r['exposure']), r['rgb_stamp_ns'], rgb, depth,
                            Intrinsics(**restored['camera'])) for r, rgb, depth in
                       zip(restored['frames'], arrays['rgb'], arrays['depth_mm'], strict=True))
    second = pickup_receipt(replay, Request(**restored['request']), **options)
    if receipt != second or elapsed > request.timeout_sec:
        raise ValueError('PICKUP_REPLAY_MISMATCH_OR_TIMEOUT')
    return dict(receipt=receipt, replay=second, elapsed_s=elapsed, timeout_s=request.timeout_sec)


def check_mapping(context, fixture, action, frames, out):
    from packing_case_export import write_snapshot
    from research.packing_newton.sensors.decisions import (
        VIEWS, Measurement, admit_next, compare_maps, volume_counts,
    )

    report = dict(action=action, views=[])
    measurement = Measurement.from_fixture(fixture)
    for stage in ('original', 'replay'):
        if stage == 'replay':
            restored = []
            transforms = json.loads((out / 'transforms.json').read_bytes())
            for index in range(len(frames)):
                directory = out / 'original/observer' / str(index)
                row = json.loads((directory / 'frame.json').read_bytes())
                raw = (directory / 'rays.bin').read_bytes()
                if digest(raw) != row['rays_sha256']:
                    raise ValueError('LIDAR_CAPTURE_MISMATCH')
                points = row['points']
                exposure = Exposure(**transforms[index]['exposure'])
                if (exposure != frames[index].exposure or exposure.request_id != action
                        or tuple(row['origin_container']) != frames[index].origin_container):
                    raise ValueError('LIDAR_EXPOSURE_MISMATCH')
                restored.append(LidarFrame(row['stamp_ns'], tuple(row['origin_container']),
                    np.frombuffer(raw, '<i4', points * 3).reshape(-1, 3),
                    np.frombuffer(raw, np.uint8, points, offset=points * 12), exposure))
            frames = tuple(restored)
        started = perf_counter()
        snapshots = observe_map(context, frames, out / stage / 'observer')
        report[stage + '_s'] = perf_counter() - started
        for tick, (view, snapshot) in enumerate(zip(VIEWS, snapshots, strict=True), 1):
            folder = out / stage / view
            write_snapshot(folder, snapshot, case_id=action, session='synthetic-P14', tick=tick,
                           scene=fixture['scene'])
            if stage == 'replay':
                comparison = compare_maps(out / 'original' / view, folder)
                report['views'].append(dict(stage=view, comparison=comparison,
                    source=asdict(snapshot.source), content_sha256=snapshot.source.content_sha256))
                if not comparison['passed']:
                    raise ValueError('WRIST_REPLAY_MISMATCH')
        if action in ('F3-open', 'F3-blocked'):
            next_box = admit_next(snapshots[-1], measurement, out / stage / 'admission')
            if stage == 'replay' and any(next_box[k] != report['next'][k]
                                         for k in ('accepted', 'reason', 'support_ratio')):
                raise ValueError('WRIST_ADMISSION_MISMATCH')
            report['next'] = next_box
            report['target_cells'] = volume_counts(snapshots[-1], measurement)
    return report


def run(manifest, out, report):
    from research.packing_newton.sensors.decisions import check_forks
    fixture = read_fixture(manifest)
    samples = json.loads((ROOT / 'research/packing_newton/fixtures/sensors/joints.json').read_bytes())
    if samples['scene_sha256'] != fixture['scene']['sha256']:
        raise ValueError('SAMPLE_SCENE_MISMATCH')
    model = MountedSensors(fixture['scene'])
    context = prepare(fixture['scene'], out / 'build')
    report.update(manifest_sha256=digest(manifest.read_bytes()), worlds={})
    for action, world in read_worlds(manifest).items():
        folder = out / action
        folder.mkdir()
        frames, transforms = [], []
        for i, sample in enumerate(samples['lidar']):
            exposure = Exposure(action, 1, sample['stamp_ns'], sample['stamp_ns'], sample['joints_rad'])
            pose = exposure.transform(model, model.container_from_base, LIDAR)
            frame = render_lidar(exposure, model, model.container_from_base, world, released=i > 0)
            frames.append(frame)
            transforms.append(dict(exposure=asdict(exposure), container_from_lidar=pose.tolist(),
                                   returns=len(frame.points_um)))
        (folder / 'transforms.json').write_bytes(canonical(transforms))
        result = check_mapping(context, fixture, action, frames, folder)
        if action in ('F1-channel', 'F2-bridge'):
            body = fixture['fixtures'][action[:2]]['new_body']
            result['pickup'] = check_pickup(model, action, samples['pickup'],
                                             fixture['bodies'][body]['dimensions'], folder)
        report['worlds'][action] = result
        (folder / 'result.json').write_bytes(canonical(result))
        print(action, 'replayed', flush=True)
    check_forks(report['worlds'])
    report['passed'] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True, help='N4 reference input.json')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True)
    report = dict(passed=False, site_status='not_evaluated', scope='synthetic wrist observations')
    try:
        run(args.manifest, args.out, report)
    except Exception as error:
        report['error'] = str(error)
        raise
    finally:
        (args.out / 'result.json').write_bytes(canonical(report))
    print(args.out / 'result.json')


if __name__ == '__main__':
    main()
