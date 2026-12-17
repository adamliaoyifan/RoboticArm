"""Read-only projection of frozen capture data and the private solver summary."""
from hashlib import sha256
from pathlib import Path
import json
import re

import cv2
import numpy as np
from luggage_mapping.plane_hypothesis import estimate_plane
from luggage_msgs.srv import SelectStudyFace


def detection(frame):
    rgb = frame.rgb
    pixels = np.ndarray((rgb.height, rgb.width, 3), np.uint8, rgb.data, strides=(rgb.step, 3, 1))
    ok, image = cv2.imencode('.jpg', pixels[:, :, ::-1] if rgb.encoding == 'rgb8' else pixels)
    if not ok:
        raise ValueError('RGB_ENCODING_FAILED')
    box = frame.box
    return dict(rgb_jpeg=image.tobytes(), detection=dict(
        bbox=list(frame.bbox), roi=list(frame.roi), depth_valid=frame.valid_depth_fraction,
        size_mm=[1000*a for a in (box.width, box.depth, box.height)],
        domain=frame.domain.domain_sha256, observation=frame.suction.observation_id,
        stamp_ns=str(rgb.header.stamp.sec*10**9+rgb.header.stamp.nanosec)))


def projection(surface, volume):
    nx, ny, nz = volume.dimensions_xyz
    inactive = ~np.asarray(volume.active, dtype=bool).reshape(nz, ny, nx).any(axis=0)
    heights = np.where(surface.state == 'unknown', np.nan, surface.surface_z_container)
    heights[surface.state == 'free'] = surface.floor_z_container_m
    layers = dict(heights=heights, inactive=inactive, measured={}, inferred={}, conflict={})
    for p in surface.planes:
        key = str(p.plane_id)
        layers['measured'][key] = p.mask.tobytes()
        try:
            estimate = estimate_plane(surface, volume, p.plane_id)
        except ValueError:
            # Measured surfaces remain visible even when the model rejects a fit.
            continue
        layers['inferred'][key] = estimate.mask4
        layers['conflict'][key] = estimate.conflict | (
            (surface.state == 'occupied') & (heights > estimate.reference_z_m + .010 + 1e-12))
    return layers


def load_summary(root, view, result, request_id):
    ref = result.visualization_ref
    if not ref:
        if result.diagnostic == 'STUDY_VERIFIED':
            raise ValueError('MISSING_VERIFICATION_SUMMARY')
        return dict(blocker=result.diagnostic, directions=[])
    path = Path(root)/ref
    if not re.fullmatch(r'[0-9a-f]{64}/summary\.json', ref) or not path.resolve().is_relative_to(Path(root).resolve()):
        raise ValueError('INVALID_SUMMARY_REFERENCE')
    data = json.loads(path.read_bytes())
    expected = dict(request_id=request_id, session_id=view.session_id, version=view.version,
                    face_id=view.selected.face_id, mask_sha256=view.selected.mask_sha256,
                    diagnostic=result.diagnostic)
    if any(data.get(k) != value for k,value in expected.items()):
        raise ValueError('STALE_SUMMARY')
    directions = [dict(direction=r['heading'], status=('已选 · ' if r['heading'] == data.get('heading') else '') + r['reason'], attempted=r['attempted'],
                       untried=r['untried']) for r in data.get('directions', [])]
    if result.diagnostic == 'STUDY_VERIFIED' and (
            len(result.segments) != 6 or not all(s.waypoint_count for s in result.segments)
            or not data.get("comparison_complete")
            or sorted(r['direction'] for r in directions) != [0,90,180,270]):
        raise ValueError('INCOMPLETE_STUDY_REPORT')

    def mm(field):
        return None if data.get(field) is None else 1000*data[field]

    return dict(directions=directions, measured_margin_mm=mm('margin_m'),
                contact_margin_mm=mm('contact_margin_m'), nominal=data.get('settled'),
                release=data.get('release'), suction_offset=data.get('offset'),
                untried=sum(r['untried'] for r in directions),
                blocker=None if result.diagnostic == 'STUDY_VERIFIED' else result.diagnostic,
                estimated_coverage=data.get('coverage'), production_decision=data.get('production_reason') or ('ACCEPTED' if 'production_reason' in data else None))


class Dashboard:
    def __init__(self, capture, summary_root):
        self.capture = capture
        self.root = summary_root
        self.summary = self.catalog = None

    def read(self):
        return self.capture.session.read()

    def diagnostic(self):
        return self.capture.diagnostic

    def snapshot(self, view):
        if self.capture.captured.source.content_sha256 != view.evidence.restored_sha256:
            raise ValueError('STALE_PROJECTION')
        return dict(projection(self.capture.surface, self.capture.captured.volume),
                    **detection(self.capture.initial))

    def select(self, request):
        return self.capture.session.select(request)

    def cancel(self, session_id, version):
        view = self.read()
        if view.state == 'REVIEWED':
            if (session_id, version) != (view.session_id, view.version):
                raise ValueError('STALE_VIEW')
            self.capture.session.reselect(view)
            self.summary = self.catalog = None
            return
        # A rejected reselection revokes C's confirmation without losing the arrival.
        reply = self.select(SelectStudyFace.Request(session_id=session_id, version=version, x=-1, y=-1))
        if reply.diagnostic != 'OUT_OF_BOUNDS':
            raise ValueError(reply.diagnostic)

    def confirm(self, request):
        response = self.capture.session.confirm(request)
        if response.diagnostic == 'COMPLETED':
            view = self.read()
            summary = load_summary(self.root, view, response.result, request.request_id)
            self.summary = view.session_id, summary
            self.catalog = None
            if response.result.visualization_ref:
                self.catalog = load_catalog(self.root, view, response.result)
        return response

    def report(self, view):
        if not self.summary or self.summary[0] != view.session_id:
            raise ValueError('STALE_REPORT')
        data = dict(self.summary[1])
        if self.capture.fresh is not None:
            data.update(detection(self.capture.fresh))
        return data

    def candidate(self, op, *, session_id, version, catalog_id, **args):
        view, catalog = self.read(), self.catalog
        if (view.state != 'REVIEWED' or view.session_id != session_id or view.version != version):
            raise ValueError('STALE_VIEW')
        if not catalog or catalog['session_id'] != session_id or catalog['version'] != version:
            raise ValueError('NO_CATALOG')
        if catalog_id != catalog['catalog_id'] and not (op == 'catalog' and catalog_id == ''):
            raise ValueError('STALE_CATALOG')
        session = self.capture.session
        data = dict(session_id=session_id, version=version, catalog_id=catalog['catalog_id'])
        if op == 'catalog' and args.keys() == {'offset'}:
            offset = args['offset']
            if type(offset) is not int or offset < 0:
                raise ValueError('INVALID_OFFSET')
            recommended = catalog['recommended_id']
            return dict(data, offset=offset, total=len(catalog['items']),
                        items=catalog['items'][offset:offset+25], recommended_id=recommended,
                        recommended=catalog['index'].get(recommended), status=catalog['status'],
                        historical=session.historical(view))
        if op == 'choose' and args.keys() == {'placement_id', 'request_id'}:
            if args['placement_id'] not in catalog['index']:
                raise ValueError('UNKNOWN_PLACEMENT')
        elif op != 'progress' or args.keys() != {'request_id'}:
            raise ValueError('INVALID_FIELDS')
        if not re.fullmatch('[A-Za-z0-9_-]{1,128}', args['request_id']):
            raise ValueError('INVALID_REQUEST')
        choice = session.choice(view, catalog_id, **args)
        data.update(placement_id=choice.placement_id, request_id=choice.request_id,
                    sequence=choice.sequence, state=choice.state, path=[], diagnostic='')
        if choice.result:
            diagnostic = choice.result.diagnostic
            data['diagnostic'] = diagnostic if re.fullmatch('[A-Za-z0-9_]+', diagnostic) else 'STUDY_FAILED'
        if choice.state == 'VERIFIED':
            try:
                data.update(load_path(self.root, data, choice.result))
            except (KeyError, OSError, TypeError, ValueError):
                data.update(state='FAILED', diagnostic='INVALID_CANDIDATE_SUMMARY')
        if session.historical(view):
            data.update(state='HISTORICAL', path=[], diagnostic='OBSERVATION_POSE_CHANGED')
        return data


def digest(identifier):
    return sha256(identifier.encode()).hexdigest()


def load_catalog(root, view, result):
    folder = Path(root)/digest(view.session_id)
    if result.visualization_ref != f'{folder.name}/summary.json':
        raise ValueError('STALE_SUMMARY')
    report = json.loads((folder/'summary.json').read_bytes())
    if 'catalog_id' not in report:
        return None  # Legacy report, or automatic preparation failed before enumeration.
    path = folder/'catalog.json'
    if not path.resolve().is_relative_to(Path(root).resolve()):
        raise ValueError('INVALID_CATALOG_REFERENCE')
    raw = path.read_bytes()
    if sha256(raw).hexdigest() != report['catalog_sha256']:
        raise ValueError('INVALID_CATALOG_DIGEST')
    catalog = json.loads(raw)
    expected = dict(session_id=view.session_id, version=view.version, catalog_id=report['catalog_id'],
                    recommended_id=report['recommended_id'], status=result.diagnostic)
    if any(catalog.get(k) != v for k, v in expected.items()):
        raise ValueError('STALE_CATALOG')
    fields = ('id', 'rank', 'heading', 'center', 'corners', 'coverage', 'margin_m', 'production_reason')
    items = [{k: row[k] for k in fields} for row in catalog['items']]
    index = {row['id']: row for row in items}
    if (len(index) != len(items) or
            catalog['recommended_id'] is not None and catalog['recommended_id'] not in index):
        raise ValueError('INVALID_CATALOG')
    return dict(expected, items=items, index=index)


STAGES = ('align', 'pick_contact', 'pick_lift', 'carry', 'place_release', 'place_retreat')


def load_path(root, data, result):
    ref = f"{digest(data['session_id'])}/requests/{digest(data['request_id'])}/summary.json"
    path = Path(root)/ref
    if result.visualization_ref != ref or not path.resolve().is_relative_to(Path(root).resolve()):
        raise ValueError('INVALID_CANDIDATE_REFERENCE')
    report = json.loads(path.read_bytes())
    if any(report[k] != data[k] for k in ('session_id', 'version', 'catalog_id',
                                          'placement_id', 'request_id', 'diagnostic')):
        raise ValueError('STALE_CANDIDATE')
    if tuple(row['name'] for row in report['path']) != STAGES:
        raise ValueError('INCOMPLETE_PATH')
    segments = []
    for row in report['path']:
        points = np.asarray(row['points'])
        if (points.dtype.kind not in 'fiu' or points.ndim != 2 or points.shape[1] != 3
                or len(points) < 2 or not np.isfinite(points).all()):
            raise ValueError('INVALID_POINTS')
        segments.append(dict(name=row['name'], points=points.tolist()))
    result = dict(path=segments, production_reason=report.get('production_reason'))
    if 'display' in report:
        display = report['display']
        fields = {'center': (3,), 'corners': (8, 3), 'release': (3,), 'coverage': ()}
        for name, shape in fields.items():
            value = np.asarray(display[name])
            if value.shape != shape or value.dtype.kind not in 'fiu' or not np.isfinite(value).all():
                raise ValueError('INVALID_TARGET')
        result['display'] = {name: display[name] for name in fields}
    return result
