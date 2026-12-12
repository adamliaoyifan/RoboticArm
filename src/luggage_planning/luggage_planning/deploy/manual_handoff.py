"""Manual scan handoff rules and immutable preview evidence. No ROS or actuator imports."""
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np

from luggage_mapping.snapshot import MapSnapshot, MapVolume, require_surface_volume_binding
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface


def encode(data):
    return json.dumps(data, sort_keys=True, allow_nan=False, separators=(',', ':')).encode()


def source_receipt(source):
    return dict(epoch=source.epoch, revision=source.map_revision, observed_revision=source.observed_revision,
        stamp_ns=source.last_integrated_stamp_ns, scene_revision=source.scene_revision,
        geometry_hash=source.geometry_hash, content_sha256=source.content_sha256)


def check_control(control, session_id, owner_id, operator_id, epoch):
    expected = dict(session_id=session_id, owner_id=owner_id, operator_id=operator_id, epoch=epoch)
    if (any(not value or control.get(key) != value for key, value in expected.items())
            or not control.get('challenge_id') or type(control.get('issued_ns')) is not int
            or control['issued_ns'] <= 0 or control.get('manual_control_exited') is not True
            or control.get('operator_confirmed') is not True or control.get('empty_confirmed') is not True):
        raise ValueError('MANUAL_HANDOFF_UNCONFIRMED')


def snapshot_artifacts(captured):
    source, volume, surface = captured.source, captured.volume, captured.surface
    if source.producer != 'observer' or source != volume.source:
        raise ValueError('OBSERVER_SOURCE_REQUIRED')
    require_surface_volume_binding(surface, volume)
    grid = dict(resolution_m=volume.resolution_m, origin_container=volume.origin_container,
                dimensions_xyz=volume.dimensions_xyz, cargo_geometry_json=volume.cargo_geometry_json,
                cargo_sensor_free_indices=volume.cargo_sensor_free_indices)
    return {'source.json': encode(asdict(source)), 'volume.json': encode(grid), 'states.bin': volume.states,
        'active.bin': bytes(volume.active), 'evidence_sources.bin': volume.evidence_sources,
        'surface.json': surface.record_json, 'confirmation.json': surface.confirmation_json,
        'surface.cdr': surface.surface_cdr}


def _snapshot(files):
    source = OperationMapSource(**json.loads(files['source.json']))
    grid = json.loads(files['volume.json'])
    volume = MapVolume(source, grid['resolution_m'], tuple(grid['origin_container']), tuple(grid['dimensions_xyz']),
        files['states.bin'], tuple(map(bool, files['active.bin'])), files['evidence_sources.bin'],
        tuple(grid['cargo_geometry_json']), tuple(grid['cargo_sensor_free_indices']))
    surface = ConfirmedSurface(files['surface.json'], files['surface.cdr'], files['confirmation.json'])
    snapshot = MapSnapshot(source, surface, volume)
    require_surface_volume_binding(surface, volume)
    return snapshot


def _validate(receipt, files):
    if (receipt.get('status') != 'PREVIEW_READY' or not all(receipt.get(k) for k in (
            'session_id', 'owner_id', 'operator_id', 'arrival_id', 'request_id', 'observation_id',
            'certificate_id', 'plan_digest', 'calibration_sha256')) or receipt['placement_mode'] not in ('floor','stack')
            or type(receipt['generation']) is not int or receipt['generation'] < 0):
        raise ValueError('INVALID_PREVIEW_RECEIPT')
    if not all(files.get(name) for name in ('prepare.cdr', 'prepared.cdr', 'checked.cdr', 'scene.cdr', 'control.json')):
        raise ValueError('INCOMPLETE_PREVIEW')
    check_control(json.loads(files['control.json']), receipt['session_id'], receipt['owner_id'],
                  receipt['operator_id'], receipt['epoch'])
    captured = _snapshot(files)
    if (captured.source.producer != 'observer' or captured.source.initialization_id
            or captured.source.verified_empty_sha256 or not captured.volume.evidence_sources.count(1)
            or any(receipt.get(k) != value for k, value in source_receipt(captured.source).items())):
        raise ValueError('PREVIEW_MAP_MISMATCH')
    return captured


def _publish(folder, receipt, files, schema):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    digests = {}
    for name, raw in files.items():
        if Path(name).name != name or name in ('..', 'handoff.json', 'handoff.sha256'):
            raise ValueError('INVALID_HANDOFF_ARTIFACT_NAME')
        (folder/name).write_bytes(raw)
        digests[name] = sha256(raw).hexdigest()
    manifest = encode(dict(receipt, schema=schema, artifacts=digests))
    (folder/'handoff.json').write_bytes(manifest)
    (folder/'handoff.sha256').write_text(sha256(manifest).hexdigest() + '\n')
    return json.loads(manifest)


def write_handoff(folder, receipt, captured, artifacts):
    """Publish once, checksum last. Interrupted output cannot be read as a preview."""
    files = snapshot_artifacts(captured)
    if set(files).intersection(artifacts):
        raise ValueError('SNAPSHOT_ARTIFACT_OVERRIDE')
    files.update(artifacts)
    _validate(receipt, files)
    return _publish(folder, receipt, files, 'manual-handoff-v1')


def export_scan(folder, scan, captured, integration_cdr):
    """An observed scan may be archived without requesting a placement."""
    source = captured.source
    if (source.epoch != scan.epoch or source.scene_revision != scan.scene_revision
            or source.config_digest != scan.config_digest or source.geometry_hash != scan.geometry_hash
            or source.last_integrated_stamp_ns <= scan.opened_ns or not integration_cdr
            or source.initialization_id or source.verified_empty_sha256 or 1 not in captured.volume.evidence_sources):
        raise ValueError('CURRENT_OBSERVED_SCAN_REQUIRED')
    files = snapshot_artifacts(captured)
    files['integration.cdr'] = integration_cdr
    row = dict(status='SCAN_ONLY', operator_id=scan.operator_id, session_id=scan.session_id,
               owner_id=scan.owner_id, calibration_sha256=scan.calibration_sha256, **source_receipt(source))
    return _publish(folder, row, files, 'manual-scan-v1')


def _read(folder, *, allow_scan=False):
    folder = Path(folder)
    if (folder.parent/(folder.name + '.revoked')).exists():
        raise ValueError('PREVIEW_REVOKED')
    manifest = (folder/'handoff.json').read_bytes()
    if (folder/'handoff.sha256').read_text().strip() != sha256(manifest).hexdigest():
        raise ValueError('PREVIEW_MANIFEST_CHANGED')
    receipt = json.loads(manifest)
    scan_only = allow_scan and receipt.get('schema') == 'manual-scan-v1'
    if not scan_only and receipt.get('schema') != 'manual-handoff-v1':
        raise ValueError('UNKNOWN_PREVIEW_VERSION')
    files = {}
    for name, expected in receipt['artifacts'].items():
        if Path(name).name != name or name == '..' or (folder/name).is_symlink():
            raise ValueError('INVALID_HANDOFF_ARTIFACT_NAME')
        files[name] = (folder/name).read_bytes()
        if sha256(files[name]).hexdigest() != expected:
            raise ValueError('PREVIEW_ARTIFACT_CHANGED:' + name)
    return receipt, _snapshot(files) if scan_only else _validate(receipt, files)


def read_handoff(folder):
    """Verified offline evidence only. Never an execution permit."""
    return _read(folder)[0]


def read_snapshot(folder):
    """Reconstruct the complete observed C1 input for export or diagnosis only."""
    return _read(folder, allow_scan=True)[1]


def target_report(volume, region):
    """Half-open native grid XYZ index bounds. Only direct sensor cells count as coverage."""
    size = volume.dimensions_xyz
    start, stop = region
    if (not len(start) == len(stop) == 3 or any(type(i) is not int for i in (*start, *stop))
            or any(not 0 <= a < b <= n for a,b,n in zip(start, stop, size))):
        raise ValueError('INVALID_TARGET_GRID_REGION')
    sources = np.frombuffer(volume.evidence_sources, dtype=np.uint8).reshape(size[::-1])
    active = np.asarray(volume.active, dtype=bool).reshape(size[::-1])
    crop = tuple(slice(a,b) for a,b in zip(start[::-1], stop[::-1]))
    target = active[crop]
    missing = target & (sources[crop] != 1)
    count = int(target.sum())
    if not count:
        raise ValueError('TARGET_OUTSIDE_ACTIVE_GRID')
    first = np.flatnonzero(missing)[:16]
    indices = np.column_stack(np.unravel_index(first, target.shape))[:, ::-1] + start
    return dict(region_xyz=region, active_target_cells=count, missing_target_cells=int(missing.sum()),
                sample_missing_indices_xyz=indices.tolist(), sensor_cells=int(np.count_nonzero((sources == 1) & active)))


def stationary(samples, *, now_ns, window_ns, age_ns, tolerance_rad):
    """Require a recent measured window in the original joint winding."""
    if (not samples or not 0 < window_ns <= age_ns or not math.isfinite(tolerance_rad)
            or tolerance_rad < 0):
        raise ValueError('MEASURED_STATIONARY_WINDOW_REQUIRED')
    stamps, positions = zip(*samples)
    q = np.asarray(positions, dtype=float)
    if (q.shape != (len(samples), 6) or not np.isfinite(q).all() or stamps[0] <= 0
            or any(b <= a for a,b in zip(stamps, stamps[1:])) or stamps[-1] - stamps[0] < window_ns
            or not 0 <= now_ns - stamps[-1] <= age_ns or now_ns - stamps[0] > age_ns + window_ns
            or np.any(np.ptp(q, axis=0) > tolerance_rad)):
        raise ValueError('STATIONARY_ARM_UNCONFIRMED')
    return samples[-1]


@dataclass
class ManualScan:
    session_id: str
    owner_id: str
    operator_id: str
    epoch: str
    scene_revision: str
    geometry_hash: str
    config_digest: str
    calibration_sha256: str
    opened_ns: int
    phase: str = 'MANUAL_SCAN'
    baseline_observed_revision: int = 0
    preview: Path = None

    def rescan(self, now_ns, observed_revision):
        if self.phase == 'REFUSED':
            raise ValueError('NEW_MANUAL_SESSION_REQUIRED')
        if self.preview:
            self.preview.with_name(self.preview.name + '.revoked').write_bytes(
                encode(dict(reason='RESCAN', stamp_ns=now_ns)))
            self.preview = None
        self.phase = 'RESCAN'
        self.opened_ns = now_ns
        self.baseline_observed_revision = max(self.baseline_observed_revision, observed_revision)

    def admit(self, captured, control, *, owner_id, calibration_sha256, valid, now_ns, age_ns, region):
        if self.phase not in ('MANUAL_SCAN', 'RESCAN'):
            raise ValueError('SCAN_OR_RESCAN_REQUIRED')
        self.phase = 'HANDOFF'
        try:
            check_control(control, self.session_id, self.owner_id, self.operator_id, self.epoch)
            source = captured.source
            if (valid is not True or source.producer != 'observer' or source != captured.volume.source
                    or owner_id != self.owner_id or source.epoch != self.epoch
                    or source.scene_revision != self.scene_revision or source.geometry_hash != self.geometry_hash
                    or source.config_digest != self.config_digest or calibration_sha256 != self.calibration_sha256
                    or source.initialization_id or source.verified_empty_sha256):
                raise ValueError('HANDOFF_AUTHORITY_MISMATCH')
            require_surface_volume_binding(captured.surface, captured.volume)
            if (source.observed_revision <= self.baseline_observed_revision or source.last_integrated_stamp_ns <= self.opened_ns
                    or not 0 <= now_ns-source.last_integrated_stamp_ns <= age_ns
                    or not self.opened_ns <= control['issued_ns'] <= now_ns):
                raise ValueError('FRESH_MANUAL_INTEGRATION_REQUIRED')
            report = target_report(captured.volume, region)
            if report['sensor_cells'] <= 0:
                raise ValueError('SENSOR_CELLS_REQUIRED')
            self.baseline_observed_revision = source.observed_revision
            self.phase = 'RESCAN' if report['missing_target_cells'] else 'READY'
            if self.phase == 'RESCAN':
                self.opened_ns = now_ns
            return report
        except Exception:
            self.phase = 'REFUSED'
            raise
