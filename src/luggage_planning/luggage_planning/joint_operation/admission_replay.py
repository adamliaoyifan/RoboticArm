"""Lossless, bounded admission evidence and replay of the production predicate.

Shared arrays are content addressed once per pinned request. Branch rows carry
exact phase transforms; candidate rows describe nominal proposals only. These
files are diagnostics, never an alternative admission or motion permission.
"""
from dataclasses import asdict, is_dataclass
import base64
import gzip
import hashlib
import json
from pathlib import Path
import time

import numpy as np


def _json_default(value):
    if isinstance(value, bytes):
        return {'bytes_base64': base64.b64encode(value).decode('ascii')}
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if is_dataclass(value):
        return asdict(value)
    raise TypeError(type(value).__name__)


def canonical(value):
    return json.dumps(value, default=_json_default, sort_keys=True,
                      separators=(',', ':'), allow_nan=False).encode()


def digest(value):
    return hashlib.sha256(canonical(value)).hexdigest()


def _decode(value):
    if set(value) == {'bytes_base64'}:
        return base64.b64decode(value['bytes_base64'], validate=True)
    return value


def pose_record(transform):
    return {'translation': list(transform.translation),
            'quaternion_xyzw': list(transform.quaternion_xyzw)}


def geometry_record(geometry, target, release_gap_m):
    from luggage_packing.attachment_geometry_adapter import placement_geometry
    view = placement_geometry(geometry)
    center, axes = view.at_release(target.translation, target.quaternion_xyzw, release_gap_m)
    return dict(attachment=geometry.to_dict(),
        grasp_transform_sha256=digest(dict(translation=geometry.t_tool_box_translation,
            quaternion_xyzw=geometry.t_tool_box_quaternion_xyzw)),
        box_from_conservative_translation=list(view.box_from_conservative_translation),
        box_from_conservative_rotation=[list(row) for row in view.box_from_conservative_rotation],
        settled_box_pose_container=pose_record(target),
        release_box_pose_container=dict(translation=[target.translation[0], target.translation[1],
            target.translation[2]+release_gap_m], quaternion_xyzw=list(target.quaternion_xyzw)),
        release_conservative_center_container=center.tolist(),
        release_conservative_rotation_container=axes.tolist())


class AdmissionReplayStore:
    """One request's durable files; exceeding the budget is a capture failure."""
    def __init__(self, directory, *, max_bytes=256*1024*1024, request_id=''):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.max_bytes, self.request_id = int(max_bytes), str(request_id)
        self.bytes_written = sum(p.stat().st_size for p in self.directory.iterdir() if p.is_file())
        self.candidates = set()
        self.sequence = 0

    def _write(self, path, raw, *, append=False):
        if self.bytes_written+len(raw) > self.max_bytes:
            raise RuntimeError('ADMISSION_REPLAY_BUDGET_EXHAUSTED')
        with path.open('ab' if append else 'xb') as stream:
            stream.write(raw)
            stream.flush()
        self.bytes_written += len(raw)

    def put(self, value):
        raw = canonical(value)
        identity = hashlib.sha256(raw).hexdigest()
        path = self.directory/(identity+'.json.gz')
        if not path.exists():
            self._write(path, gzip.compress(raw, compresslevel=1, mtime=0))
        elif gzip.decompress(path.read_bytes()) != raw:
            raise ValueError('ADMISSION_REPLAY_CONTENT_MISMATCH')
        return identity

    def record(self, snapshot_sha256, geometry, target, detail, *, candidate_id=None, branch_id=None):
        self.sequence += 1
        nominal = dict(settled_box_pose_container=pose_record(target),
                       nominal_dimensions_wdh=list(geometry.measured_dimensions_wdh))
        nominal_id = str(candidate_id) if candidate_id is not None else digest(nominal)
        if nominal_id not in self.candidates:
            self._write(self.directory/'candidates.jsonl', canonical(dict(
                schema='admission_candidate_v1', request_id=self.request_id,
                candidate_id=nominal_id, **nominal))+b'\n', append=True)
            self.candidates.add(nominal_id)
        record = dict(schema='bound_admission_replay_v1', request_id=self.request_id,
            candidate_id=nominal_id, branch_id=branch_id,
            sequence=self.sequence, monotonic_ns=time.monotonic_ns(),
            snapshot_sha256=snapshot_sha256, inputs=detail['admission_inputs'],
            expected={key:detail[key] for key in ('accepted','reason')})
        identity = self.put(record)
        self._write(self.directory/'branches.jsonl', canonical(dict(
            request_id=self.request_id, candidate_id=nominal_id, branch_id=branch_id,
            sequence=self.sequence, replay_sha256=identity, **record['expected']))+b'\n', append=True)
        return identity


def read_object(directory, identity):
    if len(identity)!=64 or any(c not in '0123456789abcdef' for c in identity):
        raise ValueError('INVALID_REPLAY_REFERENCE')
    raw = gzip.decompress((Path(directory)/(identity+'.json.gz')).read_bytes())
    if hashlib.sha256(raw).hexdigest()!=identity:
        raise ValueError('ADMISSION_REPLAY_CONTENT_MISMATCH')
    return json.loads(raw, object_hook=_decode)


def prepare_replay(record, snapshot):
    """Validate archived identity/phases and prepare the original predicate.

    Diagnostic callers may reuse this gate for a declared finite pose domain.
    The returned target is the archived container-absolute settled pose. This
    does not issue live planning permission or infer missing evidence.
    """
    from luggage_description.payload_geometry.attachment_geometry import AttachmentGeometry
    from luggage_description.payload_geometry.payload_envelope import PayloadEnvelope, frozen_limits
    from luggage_packing.attachment_geometry_adapter import placement_geometry
    from luggage_packing.selected_pose_admission import SelectedPoseAdmission
    from luggage_packing.placement_volume_query import KnownFreeVolume
    from luggage_planning.placement_prior.contracts import Transform
    inputs = record['inputs']
    if inputs['snapshot_sha256'] != digest(snapshot) or record['snapshot_sha256'] != digest(snapshot):
        raise ValueError('REPLAY_MAP_IDENTITY_MISMATCH')
    identity = hashlib.sha256(snapshot['confirmed_record_json']+snapshot['confirmation_json']).hexdigest()
    if identity != snapshot['surface_identity']:
        raise ValueError('REPLAY_SURFACE_IDENTITY_MISMATCH')
    if (inputs['surface_identity'] != snapshot['surface_identity']
            or inputs['geometry_hash'] != snapshot['confirmed_record']['geometry_hash']
            or inputs['map_revision'] != snapshot['confirmed_record']['map_revision']):
        raise ValueError('REPLAY_MAP_IDENTITY_MISMATCH')
    # The transformed target is already container-absolute. Still require
    # the captured upstream frame transform and authoritative hull identity.
    Transform(**snapshot['world_from_container'])
    if snapshot['surface']['geometry_descriptor']['geometry_hash'] != inputs['geometry_hash']:
        raise ValueError('REPLAY_HULL_IDENTITY_MISMATCH')
    raw = dict(inputs['attachment'])
    expected_digest = raw.pop('digest')
    envelope = dict(raw.pop('conservative'))
    envelope['limits'] = frozen_limits(envelope['limits'])
    for name in ('dimensions_wdh','t_tcp_box_translation','t_tcp_box_quaternion_xyzw'):
        envelope[name] = tuple(envelope[name])
    geometry = AttachmentGeometry(**raw, conservative=PayloadEnvelope(**envelope))
    if geometry.digest()!=expected_digest:
        raise ValueError('REPLAY_GEOMETRY_IDENTITY_MISMATCH')
    target = Transform(**inputs['settled_box_pose_container'])
    exact = geometry_record(geometry,target,inputs['release_gap_m'])
    for name in ('grasp_transform_sha256','box_from_conservative_translation','box_from_conservative_rotation',
                 'release_box_pose_container','release_conservative_center_container',
                 'release_conservative_rotation_container'):
        if canonical(inputs[name])!=canonical(exact[name]):
            raise ValueError('REPLAY_TRANSFORM_OR_PHASE_MISMATCH:'+name)
    verifier = KnownFreeVolume(snapshot['volume'])
    model = None
    params = inputs['solver_params']
    if params.get('support_policy') == 'continuous_plane_contact_v2' or 'support_params' in snapshot:
        from luggage_mapping.snapshot import MapVolume
        from luggage_mapping.source import OperationMapSource
        from luggage_mapping.surface import ConfirmedSurface
        from luggage_decision_tools.input_geometry import continuous_model
        from luggage_planning.placement_prior.requests import _placement_surface
        settings = snapshot['support_params']
        if any(params[k] != value for k, value in settings.items()):
            raise ValueError('REPLAY_SUPPORT_POLICY_MISMATCH')
        confirmed = ConfirmedSurface(snapshot['confirmed_record_json'], b'', snapshot['confirmation_json'])
        if canonical(_placement_surface(confirmed)[0]) != canonical(snapshot['surface']):
            raise ValueError('REPLAY_SUPPORT_SURFACE_MISMATCH')
        evidence = snapshot['volume']
        volume = MapVolume(OperationMapSource(**snapshot['map_source']), verifier.resolution,
            verifier.origin, verifier.dimensions, evidence['states'], tuple(evidence['active']),
            evidence['evidence_sources'], tuple(evidence['cargo_geometry_json']),
            elevation_evidence_digest=settings['elevation_evidence_digest'])
        model = continuous_model(confirmed, volume, snapshot['surface'], verifier,
                                 settings['min_support_ratio'], settings['support_thresholds'],
                                 bearing_policy=snapshot.get('bearing_policy', 'execute'))
    gate = SelectedPoseAdmission(snapshot['surface'],geometry.measured_dimensions_wdh,
        volume_verifier=verifier, params=params, support_model=model,
        geometry=placement_geometry(geometry), release_gap_m=inputs['release_gap_m'],
        obstacle_margin_xyz=inputs['obstacle_margin_xyz'])
    return gate, target


def replay_record(record, snapshot):
    """Replay exact captured parameters, refusing incomplete or mixed inputs."""
    try:
        gate, target = prepare_replay(record, snapshot)
        actual = gate.pose_verdict(target.translation, target.quaternion_xyzw)
        parity = all(actual[key]==record['expected'][key] for key in ('accepted','reason'))
        return dict(status='pass' if parity else 'fail', parity=parity,
            accepted=actual['accepted'], reason=actual['reason'], missing=[])
    except KeyError as error:
        return dict(status='not_evaluated',parity=None,missing=[str(error.args[0])])


def replay(directory, identity):
    record = read_object(directory,identity)
    return replay_record(record,read_object(directory,record['snapshot_sha256']))
