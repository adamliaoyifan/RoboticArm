"""Humble-only, process-isolated N4 capture from quantized LiDAR frames."""
from dataclasses import asdict, dataclass
import json
import os
import stat
import tempfile
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from luggage_mapping import observer
import numpy as np
import yaml

from research.packing_newton.cases.archive import canonical, digest


@dataclass(frozen=True)
class CaptureContext:
    geometry: Path
    config: Path
    executable: Path
    scene_revision: str
    config_digest: str
    resolution_m: float
    build_sha256: str


def _file_hashes(paths):
    return {str(path): digest(path.read_bytes()) for path in paths}


def prepare(scene: dict, out: Path) -> CaptureContext:
    """Bind the frozen hull and installed observer profile once for all workers."""
    out = out.resolve()
    out.mkdir(parents=True)
    prefix = Path(get_package_prefix('uld_occ_observer'))
    installed = prefix / 'share/uld_occ_observer/config/observer.yaml'
    config = out / 'observer.yaml'
    geometry = out / 'geometry.yaml'
    executable = out / 'capture'
    config.write_bytes(installed.read_bytes())
    descriptor = canonical(scene['geometry_descriptor'])
    geometry.write_bytes(canonical(dict(schema='uld_geometry_export_v1',
        descriptor_json=descriptor.decode(), descriptor_sha256=digest(descriptor))))
    cfg = observer.ObserverConfiguration.load(geometry, config)
    if cfg.resolution_m != .01:
        raise ValueError('N4_OBSERVER_RESOLUTION')

    source = Path(__file__).resolve().with_suffix('.cpp')
    libraries = [prefix / f'lib/libuld_occ_observer_{name}.a' for name in ('io', 'core')]
    bridge = prefix / 'lib/uld_occ_observer/occ_surface_bridge.py'
    command = ['g++', '-std=c++17', '-O3', '-I' + str(prefix / 'include'), str(source),
               *map(str, libraries), '-loctomap', '-loctomath', '-lcrypto', '-lyaml-cpp',
               '-pthread', '-o', str(executable)]
    inputs = _file_hashes([source, Path(__file__), installed, *libraries, bridge,
                           Path(observer.__file__)])
    start = time.perf_counter()
    proc = subprocess.run(command, capture_output=True, text=True)
    build = canonical(dict(command=command, returncode=proc.returncode, stderr=proc.stderr,
        seconds=time.perf_counter() - start, inputs=inputs, prefix=str(prefix),
        scene_revision=scene['sha256'], config_digest=cfg.config_digest,
        resolution_m=cfg.resolution_m, dimensions_xyz=cfg.dimensions_xyz,
        outputs=_file_hashes([geometry, config, executable]) if proc.returncode == 0 else {}))
    (out / 'build.json').write_bytes(build)
    proc.check_returncode()
    return CaptureContext(geometry, config, executable, scene['sha256'],
                          cfg.config_digest, cfg.resolution_m, digest(build))


def _bound_config(context):
    record = (context.executable.parent / 'build.json').read_bytes()
    build = json.loads(record)
    paths = [context.geometry, context.config, context.executable]
    if (digest(record) != context.build_sha256 or build['scene_revision'] != context.scene_revision
            or build['outputs'] != _file_hashes(paths)):
        raise ValueError('N4_BUILD_MISMATCH')
    cfg = observer.ObserverConfiguration.load(context.geometry, context.config)
    if (cfg.config_digest != context.config_digest or cfg.resolution_m != context.resolution_m
            or cfg.resolution_m != .01):
        raise ValueError('N4_OBSERVER_CONFIG_MISMATCH')
    return cfg


def _share_rays(store, destination, raw, sha):
    store.mkdir(exist_ok=True)
    if store.is_symlink():
        raise ValueError('N4_INVALID_RAY_STORE')
    blob = store / sha
    if not blob.exists():
        # Only a complete read-only inode can win publication across workers.
        with tempfile.NamedTemporaryFile(dir=store) as tmp:
            tmp.write(raw)
            tmp.flush()
            os.fchmod(tmp.fileno(), 0o444)
            try:
                os.link(tmp.name, blob)
            except FileExistsError:
                pass
    info = blob.lstat()
    if (not stat.S_ISREG(info.st_mode) or info.st_mode & 0o222
            or info.st_size != len(raw) or blob.read_bytes() != raw):
        raise ValueError('N4_RAY_STORE_MISMATCH')
    os.link(blob, destination, follow_symlinks=False)


def _stage_inputs(out, frames, ray_store):
    if len(frames) != 3:
        raise ValueError('N4_THREE_FRAMES_REQUIRED')
    rows = []
    previous = 0
    for index, frame in enumerate(frames):
        path = out / str(index)
        path.mkdir()
        stamp = frame.stamp_ns
        if type(stamp) is not int or not previous < stamp < 2**63:
            raise ValueError(f'N4_STAMP_ORDER at {index} ({previous} then {stamp!r})')
        previous = stamp
        origin = np.asarray(frame.origin_container, dtype=np.float64)
        if origin.shape != (3,) or not np.isfinite(origin).all():
            raise ValueError(f'N4_ORIGIN at {index}')
        xyz, terminals = np.asarray(frame.points_um), np.asarray(frame.structure_terminal)
        if (xyz.dtype != np.int32 or xyz.ndim != 2 or xyz.shape[1] != 3 or not len(xyz)
                or terminals.shape != (len(xyz),) or terminals.dtype != np.uint8
                or (terminals > 1).any()):
            raise ValueError(f'N4_INVALID_RAYS at {index}')
        raw = xyz.astype('<i4', copy=False).tobytes() + terminals.tobytes()
        row = dict(stamp_ns=stamp, origin_container=origin.tolist(), points=len(xyz),
                   structure_terminals=int(terminals.sum()), rays_sha256=digest(raw))
        if ray_store is None:
            (path / 'rays.bin').write_bytes(raw)
        else:
            _share_rays(ray_store, path / 'rays.bin', raw, row['rays_sha256'])
        (path / 'frame.json').write_bytes(canonical(row))
        rows.append(row)
    return rows


def _read_updates(out, cfg, frames):
    """Validate all three native receipts before exposing any planning snapshot."""
    updates = []
    revision = 0
    for index, frame in enumerate(frames):
        receipt = yaml.safe_load((out / str(index) / 'receipt.yaml').read_bytes())
        identity = {key: receipt[key] for key in observer.IDENTITY_FIELDS}
        revision += int(receipt['changed_keys'] > 0)
        if (receipt['status'] != 'INTEGRATED' or receipt['accepted_points'] <= 0
                or not (receipt['free_keys'] or receipt['hit_keys'])
                or receipt['raw_points'] != frame['points']
                or receipt['sensor_id'] != 'N4' or receipt['observation_id'] != f'view-{index}'
                or receipt['input_stamp_ns'] != frame['stamp_ns']
                or receipt['last_integrated_stamp_ns'] != frame['stamp_ns']
                or receipt['epoch'] != 1 or receipt['observed_revision'] != index + 1
                or receipt['map_revision'] != revision or receipt['snapshot'] != identity
                or receipt['geometry_hash'] != cfg.descriptor()['geometry_hash']
                or receipt['config_digest'] != cfg.config_digest
                or receipt['resolution_m'] != cfg.resolution_m or receipt['clock_domain'] != 'ros'):
            raise ValueError(f'N4_OBSERVER_UPDATE_MISMATCH at {index}')
        updates.append(identity)
    return updates


def _assemble(path, cfg, identity, scene_revision):
    cells = (path / 'voxels.bin').read_bytes()
    size = len(cells) // 2
    columns = [dict(x=int(x), y=int(y), active_count=int(active), known_count=int(known),
                    has_occupied=bool(occupied), top_z=float(top))
               for x, y, active, known, occupied, top in np.loadtxt(path / 'columns.tsv', ndmin=2)]
    return observer.assemble_snapshot(cfg, identity, 1, columns, cells[:size],
        scene_revision=scene_revision, request_id=f'N4-view-{path.name}',
        evidence_sources=cells[size:])


def capture_native(context: CaptureContext, frames, out: Path, *, ray_store=None):
    """Persist three native O grids and return their validated snapshot identities."""
    out.mkdir(parents=True)
    result = dict(build_sha256=context.build_sha256, passed=False, stage='inputs', completed=0)
    try:
        cfg = _bound_config(context)
        rows = _stage_inputs(out, tuple(frames), ray_store)
        result['stage'] = 'integrate'
        command = list(map(str, (context.executable, context.geometry, context.config, out)))
        start = time.perf_counter()
        proc = subprocess.run(command, capture_output=True, text=True)
        result.update(command=command, returncode=proc.returncode, stderr=proc.stderr,
                      observer_seconds=time.perf_counter() - start)
        if proc.returncode:
            raise ValueError(proc.stderr.strip() or f'N4_OBSERVER_EXIT {proc.returncode}')
        updates = _read_updates(out, cfg, rows)
        result.update(completed=len(updates), passed=True, stage='native')
        (out / 'result.json').write_bytes(canonical(result))
        return tuple(updates)
    except Exception as error:
        result['error'] = str(error)
        (out / 'result.json').write_bytes(canonical(result))
        raise


def capture(context: CaptureContext, frames, out: Path, *, ray_store=None):
    """Yield three independent immutable snapshots of one incrementally observed world."""
    updates = capture_native(context, frames, out, ray_store=ray_store)
    result = json.loads((out / 'result.json').read_bytes())
    result.update(passed=False, completed=0, stage='assemble')
    try:
        cfg = _bound_config(context)
        for index, identity in enumerate(updates):
            path = out / str(index)
            result['stage'] = f'assemble-{index}'
            start = time.perf_counter()
            snapshot = _assemble(path, cfg, identity, context.scene_revision)
            trace = dict(frame=json.loads((path / 'frame.json').read_bytes()),
                         build_sha256=context.build_sha256,
                         receipt_sha256=digest((path / 'receipt.yaml').read_bytes()),
                         source=asdict(snapshot.source), resolution_m=cfg.resolution_m,
                         dimensions_xyz=cfg.dimensions_xyz, assemble_seconds=time.perf_counter() - start,
                         states_sha256=digest(snapshot.volume.states),
                         evidence_sources_sha256=digest(snapshot.volume.evidence_sources))
            (path / 'trace.json').write_bytes(canonical(trace))
            # C1 persists the assembled snapshot. Keep raw O pages only on failure.
            (path / 'voxels.bin').unlink()
            (path / 'columns.tsv').unlink()
            result.update(completed=index + 1, passed=index == 2,
                          stage='complete' if index == 2 else 'assembled')
            (out / 'result.json').write_bytes(canonical(result))
            yield snapshot
    except Exception as error:
        result['error'] = str(error)
        (out / 'result.json').write_bytes(canonical(result))
        raise
