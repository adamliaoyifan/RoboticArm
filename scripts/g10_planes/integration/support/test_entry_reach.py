"""S20 release controls and readback of the frozen R1948 survey."""
import csv
from dataclasses import asdict, dataclass
import gzip
from hashlib import sha256
import json
import math
import os
from pathlib import Path
from time import monotonic_ns

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

from g10_planes.integration.support import held_scene as held
from g10_planes.integration.support.entry_reach import ReachModel, release_reach, tool_reach
from g10_planes.integration.support.workload import DIRECTIONS, sizes
from luggage_description.placement_rotation import PlacementRotation
from luggage_planning.joint_operation.atlas_qualification import raw_model_sha256
from luggage_planning.motion.offline_ik import Urdf, refine_to_pose
from luggage_planning.placement_prior.contracts import Transform


IDENTITY = Transform((0., 0., 0.), (0., 0., 0., 1.))
UNIT = ReachModel(np.zeros(3), 1., np.zeros(3), np.array([0., 0., 1.]), 0.)
WDH = sizes()['carryon']


def test_strict_bound_and_incomplete_inputs():
    xyz = [[0., 0., z] for z in (1., 1. + 5e-10, 1.001, np.nan)]
    result = tool_reach(UNIT, xyz, IDENTITY.quaternion_xyzw)
    assert result.excluded.tolist() == [False, False, True, False]
    assert result.reason.tolist() == ['undetermined', 'undetermined', 'excluded_by_length',
                                      'incomplete_bounds']
    assert ReachModel.from_urdf(None) is None
    assert not tool_reach(None, xyz, IDENTITY.quaternion_xyzw).excluded.any()
    assert not tool_reach(UNIT, xyz, None).excluded.any()
    assert not release_reach(UNIT, IDENTITY, None, WDH, IDENTITY, xyz).excluded.any()
    assert not release_reach(UNIT, IDENTITY, PlacementRotation(0.), WDH, None, xyz).excluded.any()


def test_full_allowed_interval_includes_a_valid_endpoint():
    # The native 50 mm release puts the nominal tool at 1.1 m. At the lower
    # allowed height the same release is inside the unit sphere.
    xyz = [[0., 0., 1.05]] * 4
    result = release_reach(UNIT, IDENTITY, PlacementRotation(0.), WDH, IDENTITY, xyz,
                           height_range_m=([.94, 1.04, np.nan, 1.2], 1.05))
    np.testing.assert_allclose(result.tool_xyz_m[:, 2], 1.1)
    assert result.excluded.tolist() == [False, True, False, False]
    assert not tool_reach(UNIT, result.tool_xyz_m, IDENTITY.quaternion_xyzw,
                          position_tolerance_m=.1).excluded.any()


def test_angular_tolerance_can_change_the_nearest_joint_position():
    model = ReachModel(np.zeros(3), 1., np.array([.2, 0., 0.]), UNIT.circle_axis, 0.)
    xyz = [[.9, 0., 0.]]
    assert tool_reach(model, xyz, IDENTITY.quaternion_xyzw).excluded[0]
    assert not tool_reach(model, xyz, (0., 0., 1., 0.)).excluded[0]
    assert not tool_reach(model, xyz, IDENTITY.quaternion_xyzw,
                          orientation_tolerance_rad=np.pi).excluded[0]


def _save(path, data):
    with path.open('x') as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
    return json.loads(path.read_bytes())


def _check_fk(urdf, model, out):
    limits = np.asarray(urdf.joint_limits())
    joints = np.random.default_rng(1948).uniform(*limits.T, size=(256, 6))
    paths = [urdf.path_to(link) for link in ('elfin_link1', 'elfin_link5', 'suction_contact_frame')]
    samples = []
    for q in joints:
        one, five, tcp = (urdf.tcp(q, path) for path in paths)
        result = tool_reach(model, tcp[None, :3, 3], Rotation.from_matrix(tcp[:3, :3]).as_quat())
        actual = np.linalg.norm(one[:3, 3] - five[:3, 3])
        samples.append((result.lower_m[0], actual, result.upper_m, result.excluded[0]))
    distances = np.array(samples)
    if out:
        np.savez_compressed(out / 'fk.npz', q_rad=joints, lower_actual_upper_excluded=distances)
    lower, actual, upper, excluded = distances.T
    assert len(joints) == 256 and not excluded.any()
    assert (lower <= actual + 1e-9).all() and (actual <= upper + 1e-9).all()


def test_s20_joint_samples_and_unsupported_chain():
    urdf = Urdf(held.s20_model()[0])
    _check_fk(urdf, ReachModel.from_urdf(urdf), None)
    urdf.joints['elfin_joint3']['rot'] = Rotation.from_euler('x', .001).as_matrix()
    assert ReachModel.from_urdf(urdf) is None


@dataclass(frozen=True)
class Grid:
    rotation: PlacementRotation
    ids: np.ndarray
    centers: np.ndarray
    first_reason: np.ndarray


def _grids(survey, source):
    requests = (survey / 'carryon/requests.jsonl').read_text().splitlines()
    for request in map(json.loads, requests):
        assert request['source'] == source['content_sha256'] and tuple(request['wdh']) == WDH
        pose, yaw = request['pose_id'], request['yaw_deg']
        with gzip.open(survey / request['grid'], 'rt') as stream:
            rows = list(csv.DictReader(stream))
        assert len(rows) == request['diagnostics']['enumerated']
        headings = np.array([float(r['yaw_rad']) for r in rows])
        xyz = np.array([[float(r[k]) for k in ('x_m', 'y_m', 'z_m')] for r in rows])
        ids = np.array([r['candidate_id'] for r in rows])
        first = np.array([r['first_reason'] for r in rows])
        for heading in np.unique(headings):
            rot = PlacementRotation(float(heading), pose in ('WHD', 'HWD'))
            degrees = round(math.degrees(heading))
            if pose == 'auto':
                assert rot.pose_id in ('WDH', 'DWH')
            else:
                assert (rot.pose_id, degrees) == (pose, yaw)
            keep = headings == heading
            assert len(set(ids[keep])) == keep.sum()
            yield pose == 'auto', f'{rot.pose_id}-{degrees}', Grid(rot, ids[keep], xyz[keep], first[keep])


def _reference(urdf, world, grid, anchor):
    """Independent distance using archived TCP and the zero-joint FK offsets."""
    def fk(link):
        return urdf.tcp(np.zeros(6), urdf.path_to(link))

    joint1 = fk('elfin_link1')[:3, 3]
    joint5 = fk('elfin_link5')[:3, 3]
    joint6 = fk('elfin_link6')
    offset = joint6[:3, 3] - joint5
    axial_offset = offset @ joint6[:3, 2]
    radius = np.linalg.norm(np.cross(offset, joint6[:3, 2]))
    tool_from_six = np.linalg.inv(fk('suction_contact_frame')) @ joint6
    wrist = np.asarray(anchor['tool']) @ tool_from_six
    shift = grid.centers - np.array(anchor['center_mm']) / 1000
    delta = Rotation.from_quat(world.quaternion_xyzw).apply(shift) + wrist[:3, 3] - joint1
    radial = np.linalg.norm(np.cross(delta, wrist[:3, 2]), axis=1)
    return np.hypot(delta @ wrist[:3, 2] - axial_offset, radial - radius)


def _endpoint(urdf, grid, batch, target):
    center = np.array(target['center_mm']) / 1000
    index, = np.flatnonzero(np.max(abs(grid.centers - center), axis=1) < 1e-8)
    rotation = Rotation.from_quat(batch.tool_quaternion_xyzw)
    tool = np.eye(4)
    tool[:3, 3] = batch.tool_xyz_m[index]
    tool[:3, :3] = rotation.as_matrix()
    row = dict(candidate_id=grid.ids[index], center_m=center.tolist(), tool=tool.tolist(),
               lower_m=batch.lower_m[index], upper_m=batch.upper_m, reason=batch.reason[index],
               excluded=bool(batch.excluded[index]), reference=target['ik'])
    np.testing.assert_allclose(tool, target['tool'], atol=1e-9, rtol=0)
    assert abs(row['lower_m'] * 1000 - target['min_j1_j5_mm']) <= 1e-6
    if 'q' in target:
        q = np.array(target['q'])
        low, high = np.array(urdf.joint_limits()).T
        assert ((q >= low) & (q <= high)).all()
        fk = urdf.tcp(q, urdf.path_to('suction_contact_frame'))
        row.update(q_rad=q.tolist(), position_error_m=np.linalg.norm(fk[:3, 3] - tool[:3, 3]),
                   angle_error_rad=(Rotation.from_matrix(fk[:3, :3]).inv() * rotation).magnitude())
    return row


def _timings(out, grids, evaluate, expected):
    """Time only resident arrays through the complete in-memory decisions."""
    rounds = []
    for i in range(6):
        modes = (True,)
        if os.environ.get('ENTRY_PHASE') == 'rehearsal':
            modes = (False, True) if i % 2 else (True, False)
        for trace in modes:
            results, stages = {}, {}
            start = monotonic_ns()
            for name, grid in grids.items():
                before = monotonic_ns() if trace else None
                results[name] = batch = evaluate(grid)
                if trace:
                    stages[name] = dict(start_ns=before, end_ns=monotonic_ns(), rows=len(grid.ids),
                                        excluded=int(batch.excluded.sum()))
            elapsed = monotonic_ns() - start
            for name, batch in results.items():
                np.testing.assert_array_equal(batch.excluded, expected[name])
            rounds.append(dict(warmup=i == 0, trace=trace, elapsed_ns=elapsed, stages=stages))
    times = [r['elapsed_ns'] for r in rounds if not r['warmup'] and r['trace']]
    report = _save(out / 'timings.json', dict(rounds=rounds, min_ns=min(times),
                   median_ns=int(np.median(times)), max_ns=max(times)))
    assert len(times) == 5 and report['max_ns'] <= 1_000_000_000


def _write_grid(path, grid, batch):
    np.savez_compressed(path, candidate_id=grid.ids, centers_m=grid.centers, yaw_rad=grid.rotation.yaw,
                        bottom_m=grid.centers[:, 2] - grid.rotation.extents(WDH)[2] / 2,
                        first_reason=grid.first_reason, tool_xyz_m=batch.tool_xyz_m,
                        tool_quaternion_xyzw=batch.tool_quaternion_xyzw, lower_m=batch.lower_m,
                        upper_m=batch.upper_m, gap_m=batch.gap_m, allowance_m=batch.allowance_m,
                        excluded=batch.excluded, reason=batch.reason.astype(str))
    with np.load(path) as rows:
        np.testing.assert_array_equal(rows['candidate_id'], grid.ids)
        np.testing.assert_array_equal(rows['excluded'], rows['reason'] == 'excluded_by_length')
        np.testing.assert_array_equal(rows['gap_m'], rows['lower_m'] - rows['upper_m'])
        return rows['excluded']


@pytest.mark.skipif('ENTRY_OUT' not in os.environ, reason='requires the frozen R1948 survey')
def test_archived_s20_releases():
    survey = Path(os.environ['survey'])
    source = json.loads((survey / 'source.json').read_bytes())
    assert source['source']['map_revision'] == 1948
    scene = Path(source['path']) / 'scene.yaml'
    reference = json.loads((Path(os.environ['CE']) / 'reach_near.json').read_bytes())
    sweep = json.loads((Path(os.environ['probe']) / 'bound1.json').read_bytes())
    out = Path(os.environ['ENTRY_OUT']) / 'reach'
    out.mkdir()
    start = monotonic_ns()
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(held, 'CONFIG', scene)
        xml, semantic = held.s20_model()
    urdf = Urdf(xml)
    model = ReachModel.from_urdf(urdf)
    cold_ns = monotonic_ns() - start
    digest = raw_model_sha256(xml, semantic)
    metadata = json.loads((scene.parent / 'metadata.json').read_bytes())
    assert digest == reference['model_sha256'] == sweep['model'] == metadata['model_sha256']
    assert abs(model.upper_m * 1000 - reference['max_j1_j5_mm']) <= 1e-6
    frame, = [f for f in yaml.safe_load(scene.read_bytes())['static_transforms']
              if f['child'] == 'container_link' and f['parent'] == 'world']
    world = Transform(frame['translation'], Rotation.from_euler('xyz', frame['rotation_rpy']).as_quat())
    geometry = held.known_geometry(WDH)
    attachment = Transform(geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw)
    _save(out / 'inputs.json', dict(source=source['source'], scene=sha256(scene.read_bytes()).hexdigest(),
          model_sha256=digest, cold_ns=cold_ns, world_from_container=asdict(world), wdh=WDH,
          tcp_from_box=asdict(attachment), attachment_id=geometry.conservative.nominal_digest,
          release_gap_m=.05, position_tolerance_m=0., orientation_tolerance_rad=0., fk_seed=1948))
    _check_fk(urdf, model, out)

    def evaluate(grid, **kwargs):
        return release_reach(model, world, grid.rotation, WDH, attachment, grid.centers, **kwargs)

    fixed, automatic, masks, endpoints = {}, {}, {}, {}
    counts = {b: 0 for b in (0, 20, 40, 60)}
    for auto, key, grid in _grids(survey, source['source']):
        (automatic if auto else fixed)[key] = grid
        batch = evaluate(grid)
        filename = ('auto-' if auto else '') + key + '.npz'
        excluded = _write_grid(out / filename, grid, batch)
        lower = _reference(urdf, world, grid, reference['poses'][key + ' entry'])
        np.testing.assert_allclose(batch.nominal_m, lower, atol=1e-9, rtol=0)
        gaps_mm = lower * 1000 - reference['max_j1_j5_mm']
        np.testing.assert_array_equal(excluded, gaps_mm > 1e-6)
        if auto:
            continue
        masks[key] = excluded
        for radius in counts:
            current = batch if radius == 0 else evaluate(grid, position_tolerance_m=radius / 1000)
            np.testing.assert_array_equal(current.excluded, gaps_mm > radius + 1e-6)
            count = int(current.excluded.sum())
            assert count == sweep['per_pose'][key]['excluded_if_radius_mm'][str(radius)]
            counts[radius] += count
        for name, target in reference['poses'].items():
            if name.split()[0] == key:
                endpoints[name] = _endpoint(urdf, grid, batch, target)

    endpoints = _save(out / 'endpoints.json', endpoints)
    assert set(fixed) == {f'{pose}-{yaw}' for pose, yaw in DIRECTIONS}
    assert set(automatic) == {'WDH-0', 'WDH-180', 'DWH-90', 'DWH-270'}
    auto_rows = sum(len(g.ids) for g in automatic.values())
    fixed_rows = sum(len(g.ids) for g in fixed.values())
    assert (auto_rows, fixed_rows) == (61480, 130100)
    assert counts == {0: 104824, 20: 102972, 40: 100833, 60: 98492}
    assert len(endpoints) == 20 and sum(r['excluded'] for r in endpoints.values()) == 13
    for row in endpoints.values():
        if row['reference'] == 'endpoint_only':
            assert row['position_error_m'] <= 1e-5 and row['angle_error_rad'] <= 1e-5
            assert not row['excluded']
        else:
            assert row['excluded'] and row['reference'] == 'excluded_by_length'
    assert endpoints['WDH-0 entry']['lower_m'] != endpoints['WDH-180 entry']['lower_m']

    # The 180-degree entry is outside, but a translation ball reaching the
    # verified near20 pose must preserve the whole set.
    entry = endpoints['WDH-180 entry']
    witness = endpoints['WDH-180 near20']
    radius = np.linalg.norm(np.subtract(entry['center_m'], witness['center_m']))
    allowed = release_reach(model, world, fixed['WDH-180'].rotation, WDH, attachment,
                            [entry['center_m']], position_tolerance_m=radius)
    assert entry['excluded'] and not allowed.excluded[0]

    # A failed seed at a witnessed endpoint cannot establish unreachability.
    tool = np.array(witness['tool'])
    ik_start = monotonic_ns()
    q, info = refine_to_pose(urdf, urdf.path_to('suction_contact_frame'), tool[:3, 3],
                             Rotation.from_matrix(tool[:3, :3]).as_quat(), np.zeros(6))
    _save(out / 'summary.json', dict(fixed_rows=fixed_rows, auto_rows=auto_rows,
          excluded_at_mm=counts, failed_seed=info, endpoint='WDH-180 near20', ik_calls=1,
          ik_elapsed_ns=monotonic_ns() - ik_start, witness_radius_m=radius))
    assert q is None and witness['reason'] == 'undetermined'
    _timings(out, fixed, evaluate, masks)
