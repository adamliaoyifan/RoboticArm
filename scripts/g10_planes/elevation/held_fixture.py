"""Controlled optical fixture and file transport through the ROS-free O library."""
from dataclasses import asdict, replace
from hashlib import sha256
from pathlib import Path
import platform
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import cv2
import numpy as np
import yaml

from luggage_mapping.height_evidence import build_height_evidence
from luggage_mapping.height_rays import ErrorBudget, FixtureCalibration
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_mapping.surface import freeze
from g10_planes.integration.support.observed_release import _columns
from g10_planes.integration.support.selection import empty_map, write_empty_config
from g10_planes.integration.support.workload import INNER


def build_observer(path):
    prefix = Path(get_package_prefix('uld_occ_observer'))
    path = Path(path).resolve()
    subprocess.run([
        'g++', '-std=c++17', '-O3', f'-I{prefix}/include', '-I/opt/ros/humble/include',
        Path(__file__).with_name('observe_windows.cpp'),
        prefix / 'lib/libuld_occ_observer_io.a', prefix / 'lib/libuld_occ_observer_core.a',
        f'-L/opt/ros/humble/lib/{platform.machine()}-linux-gnu',
        '-loctomap', '-loctomath', '-lcrypto', '-lyaml-cpp', '-o', path,
    ], check=True)
    return path


def integrate(directory, binary, initial, windows):
    """Record requests before calling O. Yield one complete native snapshot per window."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=False)
    config = ObserverConfiguration.load(*write_empty_config(directory, INNER))
    source = initial.source
    (directory/'initial.json').write_bytes(freeze(asdict(source)))
    for i, frames in enumerate(windows):
        path = directory/str(i)
        path.mkdir()
        for j, frame in enumerate(frames):
            (path/f'{j}.json').write_bytes(freeze(frame))
    with (directory/'native.log').open('wb') as log:
        subprocess.run([Path(binary).resolve(), *(str(len(w)) for w in windows)],
                       check=True, cwd=directory, timeout=90, stdout=log, stderr=log)
    for i, frames in enumerate(windows):
        path = directory/str(i)
        reply = yaml.safe_load((path/'observer-reply.yaml').read_bytes())
        before = dict(reply['before'], epoch=str(reply['before']['epoch']))
        if any(getattr(source, k) != v for k, v in before.items()):
            raise ValueError('WINDOW_OWNER_MISMATCH')
        snapshot = assemble_snapshot(config, reply['after'], source.validity_generation,
            _columns(path/'columns.csv'), (path/'states.bin').read_bytes(),
            evidence_sources=(path/'sources.bin').read_bytes(),
            scene_revision=source.scene_revision, request_id=frames[-1]['observation_id'])
        (path/'source.json').write_bytes(freeze(asdict(snapshot.source)))
        yield snapshot, dict(start=source, frames=frames, receipts=reply['receipts'])
        source = snapshot.source


# Synthetic camera only. 1 mm depth quantization, downward optical +Z.
# One physical sensor visits two calibrated stations. Bounds include sensor
# quantization, fixture perturbation and an undivided common-mode allowance.
CAMERA = dict(kind='d555', width=160, height=160, fx=80., fy=80., cx=79.5, cy=79.5,
              distortion_model='plumb_bob', distortion=[0.]*5, depth_scale_m=.001)
SENSOR = 'fixture-depth'


def deproject(model, pixels, depth):
    if model.get('distortion_model') != 'plumb_bob' or len(model['distortion']) != 5:
        raise ValueError('UNSUPPORTED_DISTORTION')
    k = np.array([[model['fx'], 0., model['cx']], [0., model['fy'], model['cy']], [0., 0., 1.]])
    xy = cv2.undistortPoints(np.asarray(pixels, dtype=float), k, np.array(model['distortion']))
    z = np.asarray(depth, dtype=float) * model['depth_scale_m']
    return np.column_stack((xy.reshape(-1, 2) * z[:, None], z))


def fixture_calibration(cx=0., cy=0., eye_z_container=1.0, reverse=False):
    stations = (('left', (cx-.04, cy, eye_z_container)), ('right', (cx+.04, cy, eye_z_container)))
    return FixtureCalibration(SENSOR, sha256(freeze(CAMERA)).hexdigest(),
                              stations[::-1] if reverse else stations,
                              ErrorBudget(.0005, .0005, .0005, .002, .0005), 0., .005)


def camera_frame(source, origin_container, stamp, surfaces, *, noise_mm=0):
    """Render a pinhole depth image of horizontal rectangles, nearest visible return only.

    Each surface is (x0, y0, x1, y1, z) in container_link metres. Neither
    rectangle boundaries nor their true heights enter the observer request.
    """
    c = CAMERA
    v, u = np.indices((c['height'], c['width']))
    rx = (u-c['cx'])/c['fx']
    ry = -(v-c['cy'])/c['fy']
    depth = np.full(u.shape, np.inf)
    for x0, y0, x1, y1, z in surfaces:
        distance = origin_container[2]-z
        x, y = origin_container[0] + distance*rx, origin_container[1] + distance*ry
        mask = (x0 <= x) & (x < x1) & (y0 <= y) & (y < y1) & (0 < distance)
        depth[mask] = np.minimum(depth[mask], distance)
    valid = np.isfinite(depth)
    pixels = np.column_stack((u[valid], v[valid]))
    raw = np.rint(depth[valid]/c['depth_scale_m']).astype(int) + noise_mm
    points = deproject(c, pixels, raw)
    return dict(sensor_id=SENSOR, observation_id=f'optical-{stamp}', stamp_ns=stamp,
                optical_frame='fixture_optical', geometry_hash=source.geometry_hash,
                clock_domain=source.clock_domain, clock_locked=True, epoch=int(source.epoch),
                transform=dict(stamp_ns=stamp, translation=list(origin_container),
                               rotation=[1., 0., 0., 0., -1., 0., 0., 0., -1.]),
                exposure_stamp_ns=stamp, sensor_model=c, depth_scale_m=c['depth_scale_m'],
                raw_indices=np.flatnonzero(valid).tolist(), raw_depth=raw.tolist(),
                points_m=points.tolist())


def measure(snapshot, inputs, calibration, *, repetitions=1):
    """Externally time the complete proposal call. Keep the owner data immutable."""
    timings = []
    for _ in range(repetitions):
        start = time.monotonic_ns()
        proposal = build_height_evidence(snapshot, calibration=calibration, **inputs)
        timings.append((time.monotonic_ns()-start)/1e9)
    return proposal, timings


def observe_plate(directory, binary, *, bounds_xy_container, z_container,
                  instance_id='', absolute_error_m=None):
    """S3/S4 fixture on the S0 grid, rendered at three independent acquisition times."""
    initial = empty_map(INNER)
    x0, y0, x1, y1 = bounds_xy_container
    eye = min(INNER[2], z_container + .75)
    calibration = fixture_calibration((x0+x1)/2, (y0+y1)/2, eye)
    if absolute_error_m is not None:
        # Ideal static setup only. Pose, extrinsics and clock are exact by
        # construction. The round-to-nearest optical depth still has a half-LSB bound.
        if not np.isfinite(absolute_error_m) or absolute_error_m < CAMERA["depth_scale_m"]/2:
            raise ValueError("BELOW_DEPTH_QUANTIZATION")
        calibration = replace(calibration, errors=ErrorBudget(0., 0., 0., absolute_error_m, 0.))
    frames = [camera_frame(initial.source, calibration.stations[i % 2][1],
                           (i+1)*1_000_000_000, [(x0, y0, x1, y1, z_container)])
              for i in range(3)]
    if instance_id:
        # Explicit single-fixture association. It carries no geometry and O ignores it.
        for frame in frames:
            frame["instance_ids"] = [instance_id]*len(frame["points_m"])
    (snapshot, inputs), = integrate(directory, binary, initial, [frames])
    (Path(directory)/'calibration.json').write_bytes(freeze(asdict(calibration)))
    return snapshot, measure(snapshot, inputs, calibration)[0]
