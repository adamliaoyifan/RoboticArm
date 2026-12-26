"""Controlled S0 release, optical observation and read-only placement probe.

The environment only sees FK feedback and rigid dimensions. The camera is
fixed to the cuboid ceiling. All poses and heights are container absolute,
while inner[2] is a length. No measured-world or robot interface is opened.
"""
from dataclasses import asdict
from functools import lru_cache
from hashlib import sha256
import csv
import json
import math
import os
from pathlib import Path
import platform
import subprocess
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_mapping.snapshot import require_surface_volume_binding
from luggage_mapping.source import source_lifecycle_progress
from luggage_planning.joint_operation.release_coverage import MAX_RELEASE_TOP_TILT_RAD
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.requests import admit_placement_targets

from g10_planes.integration.support.selection import EMPTY_INNER, empty_map, write_empty_config


def build_observer(output_path):
    """Link O's installed core once before timing the matrix."""
    prefix = Path(get_package_prefix('uld_occ_observer'))
    output = Path(output_path).resolve()
    subprocess.run([
        'g++', '-std=c++17', '-O3', f'-I{prefix}/include', '-I/opt/ros/humble/include',
        Path(__file__).with_name('observe_frame.cpp'),
        prefix / 'lib/libuld_occ_observer_io.a', prefix / 'lib/libuld_occ_observer_core.a',
        f'-L/opt/ros/humble/lib/{platform.machine()}-linux-gnu',
        '-loctomap', '-loctomath', '-lcrypto', '-lyaml-cpp', '-o', output,
    ], check=True)
    return output


@lru_cache(maxsize=1)
def _local_observer():
    directory = TemporaryDirectory()
    return build_observer(Path(directory.name) / 'observe_frame'), directory


def settle_body(released, wdh, floor=0., pitch=.02, fault=None):
    """Return settled T_container_box, fall time (ns), upper face, release tilt (rad)."""
    # Inelastic landing on a level floor, zero lateral velocity. Resolve the
    # small release tilt onto the supporting face, preserving the measured yaw.
    axes = Rotation.from_quat(released.quaternion_xyzw).as_matrix()
    depth_up = axes[2, 1] > axes[2, 2]
    top = axes[:, 1 if depth_up else 2]
    tilt = math.atan2(math.hypot(*top[:2]), top[2])
    if tilt >= MAX_RELEASE_TOP_TILT_RAD - 1e-12:
        raise ValueError('UNSUPPORTED_RELEASE_FACE_OR_TILT')
    x, y, z = released.translation
    if fault == 'offset':
        x += -4 * pitch if x >= 0 else 4 * pitch
    height = wdh[1 if depth_up else 2]
    drop = z - floor - height / 2
    if drop < -1e-9:
        raise ValueError('RELEASE_BELOW_FLOOR')
    if fault == 'wrong_top':
        depth_up = not depth_up
        height = wdh[1 if depth_up else 2]
    yaw = math.atan2(axes[1, 0], axes[0, 0])
    quaternion = Rotation.from_euler('xz', (math.pi / 2 if depth_up else 0., yaw)).as_quat()
    body = Transform((x, y, floor + height / 2), quaternion)
    fall_ns = math.ceil(math.sqrt(2 * max(0., drop) / 9.80665) * 1e9)
    return body, fall_ns, '+D' if depth_up else '+H', tilt


# Fixed pinhole calibration, independent of the OCC grid and target. +Z optical
# points down and +Y optical points along container -Y.
# A 1.58 m ceiling gives a worst-case 6.93 mm ray spacing on a 25 cm
# box. The 1 m chamber still sees ±0.625 m at the tallest 50 cm top.
_CAMERA = dict(width=480, height=480, fx=192., fy=192., cx=239.5, cy=239.5)
_OPTICAL = np.diag([1., -1., -1.])


def _camera(body, wdh, inner, floor, occluded):
    """Intersect pinhole rays with the OBB, floor and an optional opaque screen."""
    c = _CAMERA
    v, u = np.indices((c['height'], c['width']))
    optical = np.stack(((u - c['cx']) / c['fx'], (v - c['cy']) / c['fy'],
                        np.ones_like(u)), axis=-1)
    eye = np.array([0., 0., floor + inner[2]])
    rays = optical @ _OPTICAL
    axes = Rotation.from_quat(body.quaternion_xyzw).as_matrix()
    local_eye = (eye - body.translation) @ axes
    local_rays = rays @ axes
    half = np.asarray(wdh) / 2
    with np.errstate(divide='ignore'):
        a, b = (-half - local_eye) / local_rays, (half - local_eye) / local_rays
    near = np.minimum(a, b).max(axis=2)
    far = np.maximum(a, b).min(axis=2)
    # First surface only. Walls and floor are structural and excluded from
    # the cargo optical cloud by their calibrated range along each ray.
    wall = np.min(np.asarray(inner[:2]) / (2 * np.abs(rays[:, :, :2])), axis=2)
    structure = np.minimum(wall, inner[2])
    depth = np.where((near > 0) & (near <= far), np.minimum(near, structure), structure)
    if occluded:
        # A horizontal opaque sheet spanning the cuboid just below the lens.
        depth = np.minimum(depth, .1 * inner[2])
    returns = depth < structure
    points = optical[returns] * depth[returns, None]
    return eye, depth, points


def _columns(path):
    with path.open() as stream:
        return [dict(x=int(row['x']), y=int(row['y']), active_count=int(row['active_count']),
                     known_count=int(row['known_count']), has_occupied=bool(int(row['has_occupied'])),
                     top_z=float(row['top_z'])) for row in csv.DictReader(stream)]


def _withdraw_declaration(states, sources, columns, dimensions_xyz):
    """Expire the one-item fixture's entire empty prior, without any pose input.

    ReadCells uses source 2 for declared free, 1 for sensor, 0 for no evidence.
    Only the declaration expires. Unknown and inactive cells remain distinct.
    """
    state = np.frombuffer(states, dtype=np.uint8).copy()
    source = np.frombuffer(sources, dtype=np.uint8).copy()
    declared = source == 2
    state[declared] = 0
    source[declared] = 0
    # The native transport rejects structural, verified and model overlays.
    # Only sensor evidence can contribute to either count after withdrawal.
    counts = np.count_nonzero(source.reshape(dimensions_xyz[::-1]) == 1, axis=0)
    for column in columns:
        count = int(counts[column['y'], column['x']])
        column.update(known_count=count, sensor_known_count=count)
    return state.tobytes(), source.tobytes()


def _released_snapshot(directory, config, identity, source, request_id, evidence):
    columns = _columns(directory / 'native_columns.csv')
    states = (directory / 'native_states.bin').read_bytes()
    sources = (directory / 'native_sources.bin').read_bytes()

    def assemble(states, sources):
        return assemble_snapshot(config, identity, source.validity_generation, columns, states,
            evidence_sources=sources, scene_revision=source.scene_revision, request_id=request_id)

    # Validate the unmodified native pages first. Preserve acquisition identity
    # across withdrawal, and let D2 compute the digest of each distinct view.
    native = assemble(states, sources)
    evidence['native'] = asdict(native.source)
    evidence['withdrawn_declared_cells'] = sources.count(b'\x02')
    states, sources = _withdraw_declaration(states, sources, columns, config.dimensions_xyz)
    (directory / 'states.bin').write_bytes(states)
    (directory / 'sources.bin').write_bytes(sources)
    with (directory / 'columns.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns[0])
        writer.writeheader()
        for column in columns:
            writer.writerow(dict(column, has_occupied=int(column['has_occupied'])))
    return assemble(states, sources)


def _integrate(directory, initial, config, eye, points, stamp, evidence):
    source = initial.source
    frame = dict(sensor_id='held-ceiling-depth', observation_id=f'post-{stamp}',
                 optical_frame='held_ceiling_optical', clock_domain=source.clock_domain,
                 geometry_hash=source.geometry_hash, epoch=int(source.epoch), stamp_ns=stamp,
                 transform=dict(stamp_ns=stamp, translation=eye.tolist(),
                                rotation=_OPTICAL.ravel().tolist()),
                 points_m=points.tolist())
    payload = json.dumps(dict(initial=asdict(source), observation=frame),
                         allow_nan=False, separators=(',', ':')).encode()
    (directory / 'frame.json').write_bytes(payload)
    evidence['raw'] = dict(stamp_ns=stamp, intrinsics=_CAMERA, transform=frame['transform'],
                           frame_sha256=sha256(payload).hexdigest(), optical_returns=len(points))
    binary = os.environ.get('HELD_OBSERVER_EXECUTABLE') or _local_observer()[0]
    result = subprocess.run([Path(binary).resolve()], cwd=directory,
                            capture_output=True, timeout=30)
    (directory / 'receipt.yaml').write_bytes(result.stdout)
    if result.returncode:
        (directory / 'observer.stderr').write_bytes(result.stderr)
        raise ValueError('OBSERVER_FAILURE: ' + result.stderr.decode().strip())
    export = yaml.safe_load(result.stdout)
    receipt = export['receipt']
    evidence['receipt'] = {k: v for k, v in receipt.items() if k != 'profile'}
    before = dict(export['before'], epoch=str(export['before']['epoch']))
    if any(getattr(source, key) != value for key, value in before.items()):
        raise ValueError('INITIAL_OBSERVER_SOURCE_MISMATCH')
    if receipt['status'] != 'INTEGRATED':
        raise ValueError(receipt['status'])
    observed = _released_snapshot(directory, config, export['after'], source,
                                  frame['observation_id'], evidence)
    updated = observed.source
    if (not source_lifecycle_progress(source, updated)
            or updated.last_integrated_stamp_ns != stamp
            or updated.observed_revision <= source.observed_revision
            or updated.map_revision <= source.map_revision
            or updated.content_sha256 == source.content_sha256):
        raise ValueError('OBSERVER_SOURCE_DID_NOT_ADVANCE')
    return observed


class _OneFramePort(OperationRuntimePorts):
    """Use the D2 adoption logic with a finite, read-only local capture stream."""
    def __init__(self, snapshot, planned, wdh, release_ns, evidence):
        self.snapshot = snapshot
        self.evidence = evidence
        self.released = True
        self.release_stamp_ns = release_ns
        self.container = Transform((0., 0., 0.), (0., 0., 0., 1.))
        self.released_target = planned
        self.geometry = SimpleNamespace(measured_dimensions_wdh=wdh)
        self.map_port = None
        self.deadline = time.monotonic() + 5.
        self.last_release_coverage = None

    def capture(self):
        observed, self.snapshot = self.snapshot, None
        return observed

    def cancelled(self):
        return self.snapshot is None

    def record(self, name, raw):
        self.evidence[name] = json.loads(raw)


def _probe(snapshot, planned, wdh):
    require_surface_volume_binding(snapshot.surface, snapshot.volume)
    verdicts = []
    admit_placement_targets(snapshot.surface, wdh, (planned,), volume=snapshot.volume,
                            on_verdict=verdicts.append)
    return dict(verdicts[0], map_revision=snapshot.source.map_revision,
                content_sha256=snapshot.source.content_sha256)


def observe_release(released, planned, wdh, *, inner=EMPTY_INNER, floor=0., pitch=.02,
                    fault=None, path=None, release_ns=1_000_000_000, settled_ns=2_000_000_000,
                    initial=None):
    """Observe one confirmed release after retreat. No retry or next pick.

    Optional path is a dedicated evidence directory. The raw optical input
    can be replayed there with the executable built by build_observer().
    Native files have a native_ prefix. The unprefixed pages are the private
    post-release view used for both adoption and the overlap probe.
    """
    if fault not in (None, 'missing', 'old', 'before_settle', 'offset', 'occluded', 'wrong_top'):
        raise ValueError('UNKNOWN_OBSERVATION_FAULT')
    if path is None:
        with TemporaryDirectory() as directory:
            return observe_release(released, planned, wdh, inner=inner, floor=floor, pitch=pitch,
                                   fault=fault, path=directory, release_ns=release_ns,
                                   settled_ns=settled_ns, initial=initial)
    directory = Path(path)
    directory.mkdir(parents=True, exist_ok=True)
    request = dict(release_container=asdict(released), planned_container=asdict(planned),
                   wdh=wdh, inner=inner, floor_z_container=floor, pitch=pitch, fault=fault,
                   release_ns=release_ns, settled_ns=settled_ns, camera=_CAMERA)
    with (directory / 'observation_input.json').open('x') as stream:
        json.dump(request, stream, allow_nan=False)
    evidence = dict(accepted=False, reason=None, overlap_rejected=False, coverage=None,
                    release_ns=release_ns, settled_ns=settled_ns, fault=fault,
                    raw=None, after=None, next_query=None, records={})
    try:
        if not 0 < release_ns < settled_ns:
            raise ValueError('INVALID_RELEASE_RETREAT_ORDER')
        config = ObserverConfiguration.load(*write_empty_config(directory, inner, floor, pitch))
        # This adapter can reconstruct only the controlled empty declaration.
        # Compare its content, including actual cell bytes, before rebuilding O.
        declared = empty_map(inner, floor, pitch)
        if initial is None:
            initial = declared
        evidence['before'] = asdict(initial.source)
        if (initial.source != declared.source or initial.volume != declared.volume
                or initial.surface.identity != declared.surface.identity):
            raise ValueError('DECLARED_EMPTY_SOURCE_REQUIRED')
        body, fall_ns, top, tilt = settle_body(released, wdh, floor, pitch, fault)
        truth = dict(release_container=asdict(released), settled_container=asdict(body),
                     wdh=wdh, top_face=top, release_tilt_rad=tilt, fall_ns=fall_ns)
        (directory / 'truth.json').write_text(json.dumps(truth, allow_nan=False))
        evidence['truth'] = truth
        snapshot = initial
        if fault != 'missing':
            stamp = max(settled_ns, release_ns + fall_ns)
            if fault == 'old':
                stamp = release_ns
            if fault == 'before_settle':
                stamp = settled_ns - 1
            eye, depth, points = _camera(body, wdh, inner, floor, fault == 'occluded')
            np.save(directory / 'depth_m.npy', depth)
            snapshot = _integrate(directory, initial, config, eye, points, stamp, evidence)
        evidence['after'] = asdict(snapshot.source)
        port = _OneFramePort(snapshot, planned, wdh, release_ns, evidence['records'])
        try:
            adopted = port.adopt_observed_release(settled_ns)
        finally:
            evidence['coverage'] = port.last_release_coverage
        # A control query rules out unrelated hull or input refusals. Neither
        # query receives reference geometry, retained cargo or placed AABBs.
        control = evidence['empty_query'] = _probe(initial, planned, wdh)
        probe = evidence['next_query'] = _probe(adopted, planned, wdh)
        if not (control['accepted'] and not probe['accepted']
                and probe['reason'] == 'edge_occupied_overlap' and probe['penetration_columns'] > 0):
            raise ValueError('NEXT_PLACEMENT_OVERLAP_NOT_CONFIRMED')
        evidence.update(accepted=True, overlap_rejected=True)
    except ValueError as error:
        evidence['reason'] = str(error)
    (directory / 'result.json').write_text(json.dumps(evidence, allow_nan=False))
    return evidence
