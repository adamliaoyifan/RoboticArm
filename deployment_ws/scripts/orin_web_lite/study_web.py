"""HTTP boundary for one local Web Lite study page. No ROS graph access."""
import asyncio
from base64 import b64encode
from hashlib import sha256
import logging
from pathlib import Path
from secrets import token_urlsafe

from aiohttp import web
import numpy as np

from luggage_msgs.srv import ConfirmStudyFace, SelectStudyFace
from previews import study_detection
from study_candidates import SCHEMA as CANDIDATE_SCHEMA, candidate_action

HERE = Path(__file__).resolve().parent
REFERENCE = {'session_id': str, 'version': int}
SCHEMA = {**CANDIDATE_SCHEMA, 'open': {}, 'read': {}, 'snapshot': REFERENCE, 'cancel': REFERENCE,
          'select': dict(REFERENCE, x=int, y=int), 'confirm': dict(REFERENCE, confirmation_id=str)}


def summary(view):
    return dict(session_id=view.session_id, version=view.version, state=view.state,
                face_id=view.selected.face_id, mask_sha256=view.selected.mask_sha256)


def snapshot(view, data):
    e = view.evidence
    grid = e.grid
    width, height, depth = map(int, grid.shape)

    def encode(values, dtype='u1'):
        array = np.asarray(values, dtype=dtype)
        if array.shape != (height, width):
            raise ValueError('SNAPSHOT_SHAPE')
        return b64encode(array.tobytes()).decode()

    faces = []
    empty = np.zeros((height, width), dtype=bool)
    for face in view.faces:
        name = face.face_id
        mask = data['measured'][name]
        if len(mask) != width * height or sha256(mask).hexdigest() != face.mask_sha256:
            raise ValueError('SNAPSHOT_MASK')
        faces.append(dict(face_id=name, mask_sha256=face.mask_sha256,
                          measured=b64encode(mask).decode(),
                          inferred=encode(data['inferred'].get(name, empty)),
                          inferred_z=data.get('inferred_z', {}).get(name),
                          conflict=encode(data['conflict'].get(name, empty))))
    if grid.resolution != .01:
        raise ValueError('SNAPSHOT_RESOLUTION')
    return dict(summary(view), box=e.box_sequence, target=e.target_label, instance=e.instance_id,
                source=e.source_revision, restored=e.restored_revision, epoch=e.restored_epoch,
                owner=e.restored_owner, digest=e.restored_sha256, initial=e.initial_observation_id,
                origin=[grid.origin.x, grid.origin.y, grid.origin.z], width=width, height=height,
                resolution=grid.resolution, range=depth * grid.resolution, faces=faces,
                heights=encode(data['heights'], '<f4'), inactive=encode(data['inactive']),
                **study_detection(data))


def review(view, backend, result):
    report = backend.report(view)
    fields = ('directions', 'measured_margin_mm', 'contact_margin_mm', 'nominal', 'release',
              'suction_offset', 'untried', 'blocker', 'estimated_coverage', 'production_decision')
    output = {key: report.get(key) for key in fields}
    if report.get('rgb_jpeg'):
        output.update(study_detection(report))
    if result:
        output.update(diagnostic=result.diagnostic, segments=[
            dict(stage=s.stage, diagnostic=s.diagnostic, waypoint_count=s.waypoint_count,
                 duration_s=s.duration_s) for s in result.segments])
    return output


class StudyPage:
    def __init__(self, backend, placement=False):
        self.placement = placement
        self.backend = backend
        self.key = self.ticket = ''
        self.reviewed = None
        self.lock = asyncio.Lock()
        self.solving = False

    def action(self, op, body, key):
        backend = self.backend
        if op != 'open' and (not key or key != self.key):
            raise web.HTTPForbidden(text='PAGE_REPLACED')
        view = backend.read()
        if op == 'open':
            self.key = token_urlsafe()
            self.ticket = ''
            if view.state == 'SELECTED' or (self.placement and view.state == 'REVIEWED'):
                backend.cancel(view.session_id, view.version)
            return dict(key=self.key)
        if op == 'read':
            data = summary(view)
            if not view.session_id:
                data['diagnostic'] = backend.diagnostic()
            return data
        if (not view.session_id or view.session_id != body['session_id']
                or view.version != body['version']):
            raise web.HTTPConflict(text='STALE_VIEW')
        if op in CANDIDATE_SCHEMA:
            if not self.placement or view.state != 'REVIEWED':
                raise web.HTTPConflict(text='NO_REVIEW')
            return candidate_action(backend, op, body)
        if op == 'snapshot':
            data = snapshot(view, backend.snapshot(view))
            if view.state == 'REVIEWED':
                result = self.reviewed[1] if self.reviewed and self.reviewed[0] == view.session_id else None
                data['report'] = review(view, backend, result)
            return data
        if op == 'select':
            if any(not -2**31 <= body[k] < 2**31 for k in ('x', 'y')):
                raise web.HTTPBadRequest(text='INVALID_COORDINATE')
            self.ticket = ''
            reply = backend.select(SelectStudyFace.Request(**body))
            if reply.view.session_id != view.session_id:
                raise web.HTTPConflict(text=reply.diagnostic)
            current = backend.read()
            if (current.session_id, current.version) != (reply.view.session_id, reply.view.version):
                raise web.HTTPConflict(text='STALE_VIEW')
            self.ticket = reply.confirmation_id
            return dict(summary(reply.view), diagnostic=reply.diagnostic, confirmation_id=self.ticket)
        if op == 'cancel' and (view.state == 'SELECTED' or
                               (self.placement and view.state == 'REVIEWED')):
            self.ticket = ''
            backend.cancel(**body)
            return summary(backend.read())
        if view.state != 'SELECTED':
            raise web.HTTPConflict(text='NO_SELECTION')
        if not self.ticket or body['confirmation_id'] != self.ticket:
            raise web.HTTPConflict(text='INVALID_CONFIRMATION')
        self.ticket = ''
        reply = backend.confirm(ConfirmStudyFace.Request(request_id=token_urlsafe(), **body))
        if reply.diagnostic != 'COMPLETED':
            raise web.HTTPConflict(text=reply.diagnostic)
        self.reviewed = view.session_id, reply.result
        current = backend.read()
        if current.session_id != view.session_id or current.state != 'REVIEWED':
            raise web.HTTPConflict(text='STALE_RESULT')
        return dict(summary(current), placement=self.placement, report=review(current, backend, reply.result))

    async def handle(self, request):
        host = f'127.0.0.1:{request.transport.get_extra_info("sockname")[1]}'
        if (request.remote != '127.0.0.1' or request.host != host
                or request.headers.get('Origin') != f'http://{host}'):
            raise web.HTTPForbidden()
        op = request.match_info['op']
        if op not in SCHEMA:
            raise web.HTTPNotFound()
        if request.content_type != 'application/json':
            raise web.HTTPUnsupportedMediaType()
        try:
            body = await request.json()
        except ValueError:
            raise web.HTTPBadRequest(text='INVALID_JSON')
        if op == 'catalog' and type(body) is dict:
            body.setdefault('pose_id', 'ALL')
        schema = SCHEMA[op]
        if (type(body) is not dict or body.keys() != schema.keys()
                or any(type(body[k]) is not t for k, t in schema.items())):
            raise web.HTTPBadRequest(text='INVALID_FIELDS')
        if self.solving:
            raise web.HTTPConflict(text='BUSY')
        async with self.lock:
            self.solving = op == 'confirm'
            try:
                output = await asyncio.to_thread(self.action, op, body, request.headers.get('X-Study-Key'))
                response = web.json_response(output, headers={'Cache-Control': 'no-store'})
            except web.HTTPException:
                raise
            except Exception:
                logging.exception('Study backend failed during %s', op)
                raise web.HTTPServiceUnavailable(text='SOURCE_UNAVAILABLE')
            finally:
                self.solving = False
        response.enable_compression()
        return response


def create_app(backend, options=None):
    app = web.Application(client_max_size=2048)
    if options is not None:
        from study_live import StudyLive
        StudyLive(app, options)
    page = StudyPage(backend, placement=options is not None and hasattr(backend, "candidate"))
    app.router.add_post('/study/{op}', page.handle)

    async def asset(request):
        world = request.path == '/world'
        file = HERE / ('world.html' if world else request.path[1:] or 'index.html')
        headers = {
            'Cache-Control': 'no-store',
            'Content-Security-Policy': (
                "default-src 'self'; style-src 'self' 'unsafe-inline'; frame-ancestors 'self'"
                if world else "default-src 'self'; img-src 'self' data:; frame-ancestors 'none'"),
        }
        return web.FileResponse(file, headers=headers)

    for path in ('/', '/world', '/world.js', '/placement.css', '/placement.js',
                 '/placement_layer.js', '/style.css', '/dashboard.js', '/render.js', '/study.js', '/study_grid.js'):
        app.router.add_get(path, asset)
    return app
