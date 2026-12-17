"""Replay R1948 + archived CDR against the installed C session. No DDS context."""
from hashlib import sha256
from pathlib import Path

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from luggage_msgs.msg import DetectionFrame, StudyResult, StudySegment
from fixture import Fixture, O


def detection(sample):
    folder, digest = {
        'A': ('4a25856c93', 'bd4b170f93a1b2f07752ed04c57566884fe9488865c9cd242e8b08d45f59a54f'),
        'B': ('0dc66dcceb', 'a8e2b9103303b6a1ed13746e9b03390ce66ad527098e9932be05610dc4292065')
    }[sample]
    path = Path.home() / 'RoboticArm-origin-master/docs/status/evidence/orin-g10-2012' / folder
    data = (path/'frame.cdr').read_bytes()
    assert sha256(data).hexdigest() == digest
    frame = deserialize_message(data, DetectionFrame)
    box = frame.box
    bbox = frame.yolo[0].bbox.tolist()
    image = np.full((480, 640, 3), (47, 35, 22), 'u1')
    cv2.putText(image, f'Replay {sample} / no RGB archived', (48, 420),
                cv2.FONT_HERSHEY_SIMPLEX, 1, (150, 200, 210), 2)
    cv2.rectangle(image, bbox[:2], bbox[2:], (140, 242, 128), 3)
    jpeg = cv2.imencode('.jpg', image)[1].tobytes()
    return dict(rgb_jpeg=jpeg, detection=dict(bbox=bbox, size_mm=[
        n*1000 for n in (box.width, box.depth, box.height)], domain=box.id))


class Replay(Fixture):
    def __init__(self, sample='A'):
        super().__init__()
        self.image = detection(sample)
        self.session.begin()
        self.confirmed = []
        self.solve = lambda: StudyResult(diagnostic='TEST_ONLY', segments=[
            StudySegment(stage=str(i), diagnostic='TEST_ONLY') for i in range(6)])

    def diagnostic(self):
        return '等待唯一上料'

    def read(self):
        view = self.session.read()
        return self.session.begin() if self.box and view.state == 'WAITING' else view

    def select(self, request):
        return self.session.select(request)

    def cancel(self, session_id, version):
        view = self.read()
        assert (view.session_id, view.version, view.state) == (session_id, version, 'SELECTED')
        self.session.invalidate()

    def confirm(self, request):
        self.confirmed.append(request)
        return self.session.confirm(request)

    def snapshot(self, view):
        with np.load(O/'layer.npz') as layer, np.load(O/'masks.npz') as masks:
            inferred, conflict = {}, {}
            for name in ('1', '3'):
                conflict[name] = masks[f'p{name}_conflict']
                inferred[name] = masks[f'p{name}_mask4'] & ~conflict[name]
            return dict(self.image, heights=layer['z'], measured=self.box.measured,
                        inactive=np.zeros(layer['z'].shape, bool), inferred=inferred, conflict=conflict)

    def report(self, view):
        return dict(self.image, directions=[dict(direction=deg, status='TEST_ONLY')
                                            for deg in (0, 90, 180, 270)], untried=0)

    def mask(self, face):
        return np.frombuffer(self.box.measured[face], 'u1').reshape(197, 149)

    def center(self, face):
        cells = np.argwhere(self.mask(face))
        index = np.argmin(np.sum((cells - cells.mean(axis=0))**2, axis=1))
        return cells[index, ::-1].tolist()
