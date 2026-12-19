"""Same-UID local bridge. Only the operator terminal owns the live session."""
from base64 import b64decode, b64encode
from contextlib import contextmanager
from hashlib import sha256
import json
import os
import socket
import socketserver
import struct
import threading

import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from luggage_msgs.msg import StudyView
from luggage_msgs.srv import ConfirmStudyFace, SelectStudyFace
from .study_launch import installed, matching, pin, register


def address(run):
    key = sha256(os.fsencode(run)).hexdigest()
    return f'\0g10-{os.getuid()}-{key}'


def peer(connection):
    _, uid, _ = struct.unpack('3i', connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    if uid != os.getuid():
        raise PermissionError('LOCAL_USER_REQUIRED')


def encode(value):
    if isinstance(value, np.ndarray):
        return dict(array=value.dtype.str, shape=value.shape, raw=value.tobytes())
    if isinstance(value, bytes):
        return dict(binary=b64encode(value).decode())
    raise TypeError(type(value).__name__)


def decode(obj):
    if set(obj) == {'binary'}:
        return b64decode(obj['binary'], validate=True)
    if set(obj) == {'array', 'shape', 'raw'}:
        return np.frombuffer(obj['raw'], dtype=obj['array']).reshape(obj['shape'])
    return obj


def dispatch(backend, op, args):
    if op == 'read' and not args:
        return serialize_message(backend.read())
    if op == 'diagnostic' and not args:
        return backend.diagnostic()
    if op == 'select':
        return serialize_message(backend.select(SelectStudyFace.Request(**args)))
    if op == 'confirm':
        return serialize_message(backend.confirm(ConfirmStudyFace.Request(**args)))
    if op in ('catalog', 'choose', 'progress'):
        return backend.candidate(op, **args)
    view = backend.read()
    if args != dict(session_id=view.session_id, version=view.version) or not view.session_id:
        raise ValueError('STALE_VIEW')
    if op == 'snapshot':
        return backend.snapshot(view)
    if op == 'report' and view.state == 'REVIEWED':
        return backend.report(view)
    if op == 'cancel' and view.state in ('SELECTED', 'REVIEWED'):
        backend.cancel(**args)
        return None
    raise ValueError('INVALID_STUDY_OPERATION')


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        peer(self.request)
        self.request.settimeout(65)
        try:
            op, args = json.loads(self.rfile.readline(4096))
            result = dispatch(self.server.backend, op, args)
            data = json.dumps({'result': result}, default=encode, allow_nan=False)
        except Exception as error:
            data = json.dumps({'error': str(error)})
        self.wfile.write(data.encode()+b'\n')


@contextmanager
def serve(run, backend):
    with socketserver.UnixStreamServer(address(run), Handler) as server:
        server.backend = backend
        thread = threading.Thread(target=server.serve_forever, args=(.05,), daemon=True)
        thread.start()
        try:
            yield
        finally:
            server.shutdown()
            thread.join()


class LocalWeb:
    def __init__(self, run):
        self.path = address(run)

    def call(self, op, **args):
        with socket.socket(socket.AF_UNIX) as connection:
            connection.settimeout(65 if op == 'confirm' else 10)
            connection.connect(self.path)
            peer(connection)
            connection.sendall(json.dumps([op,args]).encode()+b'\n')
            with connection.makefile('rb') as stream:
                result = json.loads(stream.readline(32*1024*1024), object_hook=decode)
        if 'error' in result:
            raise ValueError(result['error'])
        return result['result']

    def read(self):
        try:
            return deserialize_message(self.call('read'), StudyView)
        except ConnectionRefusedError:
            return StudyView(state='WAITING')

    def diagnostic(self):
        try:
            return self.call('diagnostic')
        except ConnectionRefusedError:
            return '等待 packing.sh g10 1 --plane-study'

    def snapshot(self, view):
        return self.call('snapshot', session_id=view.session_id, version=view.version)

    def report(self, view):
        return self.call('report', session_id=view.session_id, version=view.version)

    def select(self, request):
        return deserialize_message(self.call('select', session_id=request.session_id, version=request.version,
                                             x=request.x, y=request.y), SelectStudyFace.Response)

    def confirm(self, request):
        return deserialize_message(self.call('confirm', session_id=request.session_id, version=request.version,
            confirmation_id=request.confirmation_id, request_id=request.request_id), ConfirmStudyFace.Response)

    def candidate(self, op, **args):
        return self.call(op, **args)

    def cancel(self, session_id, version):
        self.call('cancel', session_id=session_id, version=version)


@contextmanager
def open_backend(args):
    from luggage_description.sensor_extrinsics import load_preview
    from . import guided

    installed()
    record = matching('local', pin(args.prescan, args.scene))
    # Registry locks identify the local terminal. Check the live graph and
    # integrated map receipt before exposing the HTTP page.
    info = guided.discover(guided.settings(guided.DEFAULT_CONFIG))
    if str(info['run']) != record['run'] or info['folder'].resolve() != args.prescan.resolve():
        raise ValueError('STUDY_MISMATCH live run or checkpoint')
    if info['location'] != 'external' or info['input_sources'] != ['lidar']:
        raise ValueError('EXTERNAL_LIDAR_MAP_REQUIRED')
    load_preview(guided.DEFAULT_CONFIG.with_name('g10_camera_preview.yaml'), info['profile'])
    with register('web', dict(record, port=args.port)):
        yield LocalWeb(record['run'])
