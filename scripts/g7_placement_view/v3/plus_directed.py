"""Fresh J+ candidate requests for the isolated f06f two-box fixture."""
from copy import deepcopy
from hashlib import sha256
import json
import shutil
from time import monotonic, sleep
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from luggage_msgs.srv import PrepareStudyCandidate
from luggage_perception.frozen_suction_service import binding_to_message
from luggage_perception.ros_suction_domain import domain_to_message
from luggage_planning.deploy.study_evidence import Recapture


class DirectedCapture:
    def __init__(self, f, pickup_detector, directory, initial):
        self.f, self.detector, self.directory = f, pickup_detector, directory
        self.generation = initial.domain.generation
        self.instance = initial.domain.instance_id
        self.stamp = f.observer.stamp * 10**9
        self.clock, = (p for p in f.owner.publishers if p.topic_name == '/clock')

    def __enter__(self):
        self.client = self.f.owner.create_client(PrepareStudyCandidate, '/g10/study/prepare_candidate')
        assert self.client.wait_for_service(timeout_sec=5.)
        return self

    def __exit__(self, *exc):
        self.f.owner.destroy_client(self.client)
        # f06f starts the next box at scan time minus 900 ms. Advance its clock
        # past the extra candidate frames so detector stamps never go backwards.
        second = (self.stamp + 10**9 - 1) // 10**9
        if second > self.f.observer.stamp:
            self.f.observer.advance_clock(second)

    def folder(self, request_id):
        return self.directory/sha256(request_id.encode()).hexdigest()

    def capture(self, request_id, confirmed, entered):
        """Generate the next five new stamps, after the original f06f acquisition."""
        self.stamp += 500_000_000
        assert self.stamp > confirmed
        joints = deepcopy(self.f.messages[-1])
        joints.header.stamp = Time(nanoseconds=self.stamp).to_msg()
        self.clock.publish(Clock(clock=joints.header.stamp))
        self.f.publishers[-1].publish(joints)
        frame, domain = self.detector.observe(self.f.pickup_tcp, joints.header.stamp,
                                               self.instance, self.generation)
        folder = self.folder(request_id)
        shutil.copytree(self.f.directory.parent/'pickup'/str(self.generation), folder)
        (folder/'joints.cdr').write_bytes(serialize_message(joints))
        observed = self.f.root.observed_contacts.retain(
            domain, frame.box, request_id=request_id, observation_id=self.instance+'-'+request_id,
            deadline=monotonic()+5., cancelled=lambda:False)
        assert observed.retained, observed.reason
        binding = binding_to_message(observed.observation.binding)
        return Recapture(frame.box, domain_to_message(domain), binding, self.stamp, tuple(joints.position))

    def submit(self, wire):
        (self.folder(wire.request_id)/'candidate.cdr').write_bytes(serialize_message(wire))
        future = self.client.call_async(wire)

        def wait():
            deadline = monotonic()+36.
            while not future.done() and monotonic() < deadline:
                sleep(.01)
            assert future.done(), 'candidate service timeout'
            return future.result().result
        return wait


def audit_path(folder, description):
    """The J+ fixture has its own URDF. Use the viewer transform chain with that model."""
    from perception_web.scene import Scene, origin, values

    scene = SimpleNamespace(names=[], chain=[], container=np.eye(4))
    for joint in ET.fromstring(description).findall('joint'):
        axis = None
        if joint.get('type') == 'revolute':
            scene.names.append(joint.get('name'))
            axis = values(joint.find('axis'), 'xyz')
        scene.chain.append((joint.find('parent').get('link'), joint.find('child').get('link'),
                            origin(joint), joint.get('name'), axis))

    path = json.loads((folder/'path.json').read_bytes())
    assert [s['name'] for s in path] == [
        'align', 'pick_contact', 'pick_lift', 'carry', 'place_release', 'place_retreat']
    count = 0
    for segment in path:
        leg = json.loads((folder/'legs'/(segment['name']+'.json')).read_bytes())
        assert set(segment) == {'name', 'points'} and len(segment['points']) >= 2
        for point, knot in zip(segment['points'], leg['knots'], strict=True):
            q = dict(zip(leg['joint_names'], knot['positions'], strict=True))
            frames = Scene.matrices(scene, [q[name] for name in scene.names])
            np.testing.assert_allclose(point, frames['suction_contact_frame'][:3, 3], atol=1e-6, rtol=0)
            count += 1
    return count
