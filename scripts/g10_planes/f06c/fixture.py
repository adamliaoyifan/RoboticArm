"""Fixed archived O map and deliberately marked synthetic box observations."""
from hashlib import sha256
import json
import math
import os
from pathlib import Path

import numpy as np
import yaml

from luggage_msgs.msg import DetectedLuggage, StudyEvidence, StudyResult
from luggage_msgs.srv import ConfirmStudyFace, SelectStudyFace
from luggage_perception.frozen_suction_observation import FrozenObservationBinding
from luggage_perception.frozen_suction_service import binding_to_message
from luggage_perception.observed_suction_domain import ObservedSuctionDomain
from luggage_perception.ros_suction_domain import domain_to_message
from luggage_planning.deploy.study_evidence import ObservedBox, Recapture
from luggage_planning.deploy.study_session import StudySession


SCAN = Path.home() / 'robotarm_bags/g10-prescan-20261215-1759'
O = (Path(os.environ['G7_PLAN']).parents[1] /
     'status/evidence/g10-planes-g6/v3/F03B/live3/candidate')
CONFIRMED = 5_000_000_000


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def observed():
    assert digest(O/'layer.npz') == 'd935f57865fbc2ede2efbb1c1b456af198cd36da721b7a9f9c0eb4ca60155a07'
    with np.load(O/'layer.npz') as layer:
        labels = layer['labels']
    scene = yaml.safe_load((SCAN/'scene.yaml').read_text())['static_transforms'][0]
    meta = json.loads((SCAN/'metadata.json').read_text())
    restored = json.loads((O/'planes.json').read_text())
    source = restored['source']
    e = StudyEvidence(operator_id='test', box_sequence=1, target_label='P3',
                      instance_id='synthetic-arrival', generation=3,
                      source_sha256=meta['checkpoint_sha256'],
                      source_revision=meta['identity']['map_revision'],
                      restored_owner='test-restore-O', restored_epoch=source['epoch'],
                      restored_revision=source['map_revision'], restored_sha256=source['content_sha256'],
                      live_stream='test-rgbd', scene_sha256=digest(SCAN/'scene.yaml'),
                      calibration_sha256=meta['calibration_sha256'], model_sha256=meta['model_sha256'],
                      config_sha256=source['config_digest'], initial_observation_id='test-initial',
                      initial_domain_sha256='a'*64, initial_stamp_ns=CONFIRMED-1,
                      start_state_stamp_ns=CONFIRMED-2, start_joints=[0.]*6)
    g = e.grid
    g.frame_id, g.geometry_hash = scene['child'], source['geometry_hash']
    g.shape, g.resolution = [149, 197, 159], restored['resolution_m']
    g.origin.x, g.origin.y = restored['origin_xy_m']
    g.origin.z = restored['floor_z_container_m']
    t = e.world_from_container
    t.translation.x, t.translation.y, t.translation.z = scene['translation']
    yaw = scene['rotation_rpy'][2]
    t.rotation.z, t.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return ObservedBox(e, {str(i): (labels == i).tobytes() for i in np.unique(labels) if i > 0})


def capture(request_id, confirmed_ns, steady_ns):
    domain = domain_to_message(ObservedSuctionDomain(
        'test-box', 'synthetic-arrival', 3, confirmed_ns+1, 'world', 1, 'b'*64,
        (0., 0., .1), (0., 0., 0., 1.), (.4, .3, .2), (1., 0., 0.), (0., 1., 0.),
        (0., 0., 1.), -.2, (0., 0.), .01, (1, 1), b'\x01'))
    box = DetectedLuggage(id=domain.box_id, header=domain.header, width=.4, depth=.3, height=.2,
                          pose=domain.box_pose_world, top_surface_valid=True, height_valid=True,
                          height_source=DetectedLuggage.HEIGHT_SOURCE_MEASURED_SUPPORT)
    binding = binding_to_message(FrozenObservationBinding(
        request_id, domain.domain_sha256, 'test-only', box.id, domain.generation, confirmed_ns+1,
        domain.contact_model_hash, domain.domain_sha256, 'c'*64, 'd'*64))
    return Recapture(box, domain, binding, confirmed_ns+2, (0.,)*6)


def click(view, x, y):
    return SelectStudyFace.Request(session_id=view.session_id, version=view.version, x=x, y=y)


def confirm(selected, request_id='test-request'):
    return ConfirmStudyFace.Request(session_id=selected.view.session_id, version=selected.view.version,
                                    confirmation_id=selected.confirmation_id, request_id=request_id)


class Fixture:
    def __init__(self):
        self.box = observed()
        y, x = np.unravel_index(self.box.measured['3'].index(1), (197, 149))
        self.xy = int(x), int(y)
        self.calls = []
        self.now = 0
        self.capture, self.solve = capture, lambda: StudyResult(diagnostic='COUNTED')
        self.session = StudySession(lambda: self.box, self.recapture, self.submit, lambda: CONFIRMED,
                                    timeout_ns=10**9, steady_ns=lambda: self.now)

    def recapture(self, *args):
        self.calls.append('capture')
        return self.capture(*args)

    def submit(self, request):
        self.calls.append('prepare')
        self.sent = request
        return self.solve

    def select(self):
        return self.session.select(click(self.session.begin(), *self.xy))
