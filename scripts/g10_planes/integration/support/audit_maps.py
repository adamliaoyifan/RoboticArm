"""S0b read-only map benchmark and independent checks of archived S0 requests."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
import os
from pathlib import Path
from statistics import median
from time import monotonic_ns

import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from scipy.spatial.transform import Rotation
import yaml

from g10_planes.f03b.snapshot import restore
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.placement_rotation import PlacementRotation
from luggage_description.scene_mesh_utils import container_collision_mesh_path, container_model_name
from luggage_description.scene_tf_config_utils import world_transform
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.motion.planning_scene_client import load_stl_mesh_msg, build_mesh_collision_object
from luggage_planning.placement_prior.contracts import Snapshot, Transform

from .audit_held import LEGS, check_knots, raw, read
from .held_maps import build_maps
from .held_scene import CONFIG, HeldCase, WORLD
from .selection import empty_map
from .workload import AUTO, DIRECTIONS, INNER, sizes


def deployment(scene, current):
    config = yaml.safe_load(CONFIG.read_text())
    assert descriptor_from_scene_config(config).geometry_hash == current.source.geometry_hash
    xyz, rpy = world_transform(config, 'container_link')
    frame = Transform(xyz, Rotation.from_euler('xyz', rpy).as_quat())
    walls = {'cuboid_' + name for name in ('floor', 'roof', 'left', 'right', 'rear')}
    scene.world.collision_objects = [o for o in scene.world.collision_objects if o.id not in walls]
    mesh = load_stl_mesh_msg(container_collision_mesh_path(config))
    scene.world.collision_objects.append(build_mesh_collision_object(
        container_model_name(config), frame.translation, frame.quaternion_xyzw, mesh))
    StaticWorldAdmission(config, frame).admit(scene)
    return frame


def prepare(root, reader, output):
    manifest = read(root/'v2/inputs.json')
    for path, digest in manifest['digests'].items():
        assert sha256(Path(path).read_bytes()).hexdigest() == digest, path
    survey = root/'selection/survey'
    controls = root/'v2/controls/native'
    source = read(survey/'source.json')
    fixed = manifest['frozen']
    previous = Path.cwd()
    try:
        os.chdir(output)
        field, _ = restore(Path(source['path']), reader)
        assert Path('native.bin').read_bytes() == (survey/'native.bin').read_bytes()
    finally:
        os.chdir(previous)
    assert asdict(field.source) == manifest['field'] == source['source']
    empty = empty_map(inner=INNER)
    assert asdict(empty.source) == fixed['source'] and empty.surface.identity == fixed['surface']
    assert bytes(empty.volume.active) == (controls/'active.bin').read_bytes()
    assert empty.volume.states == (controls/'states.bin').read_bytes()
    cases = {}
    for label, current in [('empty', empty), ('R1948', field)]:
        scene = decode_scene((controls/'base.cdr').read_bytes())
        assert input_key('initial', scene) == fixed['base']
        frame = WORLD if label == 'empty' else deployment(scene, current)
        s = current.source
        base = Snapshot(s.scene_revision, s.map_revision, s.geometry_hash, fixed['model'],
                        frame, current.surface.surface_cdr, serialize_message(scene))
        (output/f'{label}.cdr').write_bytes(base.scene_cdr)
        members = {}
        for name, wdh in sizes().items():
            case = HeldCase(name, wdh, base, Transform(**fixed['world_from_tcp']))
            initial = read(controls/f'{name}-initial.json')
            assert initial['wdh'] == list(wdh)
            assert case.tcp_from_box.inverse() == Transform(**initial['box_from_tcp'])
            members[name] = case
        cases[label] = current, members
    return cases


def field_requests(root, field):
    count = 0
    for name in sizes():
        path = root/'selection/survey'/name/'requests.jsonl'
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        assert [(r['pose_id'], r['yaw_deg']) for r in rows] == [*DIRECTIONS, AUTO]
        for row in rows:
            assert row['source'] == field.source.content_sha256 and row['case_id'] == name
            assert not row['targets'] and row['motion'] == 'not_evaluated'
            count += 1
    return dict(requests=count, eligible=0, motion='not_evaluated')


def empty_paths(root, empty, cases, output):
    # The original 3D volume is universally empty. This proves zero intersections
    # with every swept body, including between samples, only for this fixture.
    volume = empty.volume
    assert not volume.cargo_geometry_json and all(volume.active)
    assert not np.any(np.frombuffer(volume.states, np.uint8) != 1)
    seen, paths = set(), []
    for shard in range(5):
        directory = root/f'v2/matrix{shard}/native'
        records = read(directory/'manifest.json')['records']
        assert (directory/'states.bin').read_bytes() == volume.states
        assert (directory/'active.bin').read_bytes() == bytes(volume.active)
        for line in (directory/'results.jsonl').read_text().splitlines():
            row = json.loads(line)
            seen.add((row['name'], row['pose'], row['yaw']))
            assert row['source'] == empty.source.content_sha256
            if not row['planned']:
                continue
            route = read(directory/row['label']/'path.json')
            case = cases[row['name']]
            scenes = build_maps(empty, case, WORLD.compose(Transform(**route['target'])), owner='empty')
            counts = {}
            for record in records[row['record_begin']:row['record_end']]:
                if record['kind'] != 'view_certification_request':
                    continue
                req = deserialize_message(raw(directory, record), ValidateRouteV2.Request)
                if req.route_digest != route['digest']:
                    continue
                leg, = req.legs
                actual, = req.load_state_scenes
                assert leg.edge_id == LEGS[len(counts)]
                check_knots(leg, route['legs'][len(counts)], req)
                expected = scenes.retreat if leg.edge_id == 'place_retreat' else scenes.carry
                assert decode_scene(expected.scene_cdr) == actual
                counts[leg.edge_id] = leg.n_samples
            assert tuple(counts) == LEGS
            paths.append(dict(shard=shard, label=row['label'], digest=route['digest'],
                              samples=counts, raw_blocked=0, missed=0))
    assert seen == {(name, *item) for name in sizes() for item in (*DIRECTIONS, AUTO)}
    assert paths
    (output/'paths.json').write_text(json.dumps(paths, indent=2))
    return dict(requests=len(seen), paths=len(paths), raw_blocked=0,
                samples=sum(sum(p['samples'].values()) for p in paths))


def measure(scenarios, output, smoke):
    # These central poses exercise phase encoding only. They grant no target eligibility.
    jobs = [(label, name, depth) for label in scenarios
            for name in sizes() if not smoke or name == 'carryon' for depth in (False, True)]
    rows = []
    archive = output/'phases'
    archive.mkdir()
    with (output/'trials.jsonl').open('x') as stream:
        for repeat in range(1 if smoke else 6):
            for label, name, depth in jobs if repeat % 2 == 0 else reversed(jobs):
                current, members = scenarios[label]
                case = members[name]
                axis = 'D' if depth else 'H'
                height = case.wdh[1 if depth else 2]
                center = (0., 0., current.volume.origin_container[2] + height/2)
                target = case.world.world_from_container.compose(
                    Transform(center, PlacementRotation(0., depth).quaternion()))
                capture = {}
                trial = dict(scenario=label, case=name, repeat=repeat, axis=axis,
                             source=current.source.content_sha256, wdh=case.wdh,
                             target=asdict(target), frame=asdict(case.world.world_from_container))
                start = monotonic_ns()
                try:
                    result = build_maps(current, case, target, owner=label, capture=capture.__setitem__)
                    elapsed = monotonic_ns() - start
                    trial.update(elapsed_ns=elapsed, start_ns=start, report=result.report)
                    assert result.report['height_m'] == height and result.report['axis'] == axis
                    assert elapsed <= 12_000_000_000
                except Exception as exc:
                    trial.update(error=repr(exc), elapsed_ns=monotonic_ns()-start)
                    (output/'failure.json').write_text(json.dumps(trial, indent=2))
                    for phase, cdr in capture.items():
                        (output/f'failed-{phase}.cdr').write_bytes(cdr)
                    raise
                for phase, cdr in capture.items():
                    path = archive/(result.report[phase]['cdr_sha256'] + '.cdr')
                    if not path.exists():
                        path.write_bytes(cdr)
                stream.write(json.dumps(trial)+'\n')
                stream.flush()
                rows.append(trial)
            print(f'completed round {repeat} ({len(rows)} cold builds)', flush=True)
    groups = []
    for label, name, depth in jobs:
        axis = 'D' if depth else 'H'
        samples = [r for r in rows if (r['scenario'], r['case'], r['axis']) == (label, name, axis)]
        assert len({r['report']['blocked_sha256'] for r in samples}) == 1
        assert len({r['report']['key'] for r in samples}) == 1
        times = [r['elapsed_ns']/1e9 for r in samples[1:]]
        group = dict(scenario=label, case=name, axis=axis, n=len(times),
                     boxes=samples[0]['report']['boxes'])
        if times:
            assert len(times) == 5
            group.update(min_s=min(times), median_s=median(times), max_s=max(times))
        groups.append(group)
    return groups


def main():
    if not __debug__:
        raise RuntimeError('Audit requires enabled assertions')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, help='S0 evidence root')
    parser.add_argument('reader', type=Path, help='D2 checkpoint restore executable')
    parser.add_argument('output', type=Path)
    parser.add_argument('--smoke', action='store_true')
    args = parser.parse_args()
    root, output = args.root.resolve(), args.output.resolve()
    output.mkdir()
    scenarios = prepare(root, args.reader.resolve(), output)
    summary = dict(field=field_requests(root, scenarios['R1948'][0]), effects=0)
    if not args.smoke:
        summary['controlled'] = empty_paths(root, *scenarios['empty'], output)
    summary['groups'] = measure(scenarios, output, args.smoke)
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')


if __name__ == '__main__':
    main()
