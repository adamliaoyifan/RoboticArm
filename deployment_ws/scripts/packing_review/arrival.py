"""Bind one confirmed manual load to its measured suction domain."""
import json
import re
from secrets import randbelow
from time import monotonic
from uuid import uuid4


TOPIC = '/luggage/current_box'


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 10**9 + stamp.nanosec


class Arrival:
    def __init__(self, node):
        self.node = node
        self.publisher = None

    def __enter__(self):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        if self.node.count_publishers(TOPIC):
            raise ValueError('CURRENT_BOX_PUBLISHER_CONFLICT')
        self.instance_id = 'manual-' + uuid4().hex
        # Reserve the next nonzero uint32 epoch for clearing the tracker.
        self.generation = 1 + randbelow(2**32 - 2)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.node.create_publisher(String, TOPIC, qos)
        try:
            self.require_owner()
            self.opened_ns = self.node.get_clock().now().nanoseconds
            self.publish(self.instance_id, self.generation)
            return self
        except BaseException:
            self.node.destroy_publisher(self.publisher)
            self.publisher = None
            raise

    def require_owner(self):
        if self.publisher is None or self.node.count_publishers(TOPIC) != 1:
            raise ValueError('CURRENT_BOX_PUBLISHER_CONFLICT')

    def publish(self, instance_id, generation):
        from std_msgs.msg import String
        data = dict(schema=2, id=instance_id, generation=generation)
        self.publisher.publish(String(data=json.dumps(data)))

    def __exit__(self, exc_type, exc, traceback):
        from rclpy.duration import Duration
        try:
            self.require_owner()
            self.publish('', self.generation + 1)
            if not self.publisher.wait_for_all_acked(Duration(seconds=1)):
                raise TimeoutError('CURRENT_BOX_CLEAR_UNACKNOWLEDGED')
        finally:
            self.node.destroy_publisher(self.publisher)
            self.publisher = None

    def matches(self, ports, domain):
        stamp = stamp_ns(domain)
        return (domain.instance_id == self.instance_id
                and domain.generation == self.generation and stamp > self.opened_ns
                and 0 <= ports.now() - stamp <= ports.args.max_age_ms * 10**6)

    def wait(self, ports, deadline, *, after_ns=0):
        while monotonic() < deadline:
            self.require_owner()
            if (ports.domains and self.matches(ports, ports.domains[-1])
                    and stamp_ns(ports.domains[-1]) > after_ns):
                return ports.domains[-1]
            ports.executor.spin_once(timeout_sec=.03)
        raise TimeoutError('FRESH_MANUAL_PICKUP_DOMAIN_REQUIRED')

    def guard(self, ports, box, domain):
        self.require_owner()
        # DetectedLuggage.id may be the generic "detected_box" label.
        if (not domain.valid or not self.matches(ports, domain) or domain.box_id != box.id
                or not ports.domains or not self.matches(ports, ports.domains[-1])
                or domain.header != box.header):
            raise ValueError('MANUAL_PICKUP_IDENTITY_MISMATCH')


class PickupIdentity:
    """Join the detector's frozen calibration to the exact measured acquisition."""

    topic = '/luggage/pickup_identity'

    def __init__(self, node, launch):
        from collections import deque
        from std_msgs.msg import String
        self.contact_hash = launch.get('pickup_profile', {}).get('contact_model_hash')
        if 'pickup_profile' in launch and not valid_digest(self.contact_hash):
            raise ValueError('INVALID_CONTACT_MODEL_HASH')
        self.profile = launch.get('profile_sha256')
        if 'profile_sha256' in launch and not valid_digest(self.profile):
            raise ValueError('INVALID_PREVIEW_PROFILE')
        self.node = node
        self.messages = deque(maxlen=32)
        if self.profile:
            node.create_subscription(String, self.topic, self.messages.append, 32)

    def check_owner(self):
        if self.node.count_publishers(self.topic) != int(bool(self.profile)):
            raise ValueError('PICKUP_PROFILE_SOURCE_MISMATCH')

    def bind(self, ports, domain, deadline, files):
        self.check_owner()
        if self.contact_hash and domain.contact_model_hash != self.contact_hash:
            raise ValueError('CONTACT_MODEL_HASH_MISMATCH')
        if not self.profile:
            return {}
        stamp = stamp_ns(domain)
        while monotonic() < deadline:
            for message in reversed(self.messages):
                data = json.loads(message.data)
                if type(data.get('stamp_ns')) is not int or data['stamp_ns'] != stamp:
                    continue
                files['pickup_identity.json'] = message.data.encode()
                if (data.get('instance_id') != domain.instance_id
                        or type(data.get('generation')) is not int or data['generation'] != domain.generation
                        or data.get('profile_sha256') != self.profile
                        or not valid_digest(data.get('floor_sha256'))):
                    raise ValueError('PICKUP_PROFILE_OR_FLOOR_MISMATCH')
                floor = data['floor_sha256']
                if ports.previous and floor != ports.previous.receipt['floor_sha256']:
                    raise ValueError('FROZEN_FLOOR_CHANGED')
                return dict(profile_sha256=self.profile, floor_sha256=floor, pickup_stamp_ns=stamp,
                            instance_id=domain.instance_id)
            ports.executor.spin_once(timeout_sec=.02)
        raise TimeoutError('MATCHING_PICKUP_IDENTITY_UNAVAILABLE')


def valid_digest(value):
    return isinstance(value, str) and bool(re.fullmatch('[a-f0-9]{64}', value))


def guarded_ports(base):
    """Keep both static and online previews on the same hardware-only checks."""
    class ManualPreviewPorts(base):
        previous = None
        stage = 'session'

        def preview(self, scan, captured, request_id, files, deadline):
            if self.previous:
                self.stage = 'post_placement'
                self.previous.check_update(scan, captured, self.arrival)
                files['previous_box.json'] = json.dumps(dict(
                    request_id=self.previous.receipt['request_id'], top_cells=self.previous.top_cells)).encode()
            self.stage = 'scene'
            receipt = super().preview(scan, captured, request_id, files, deadline)
            receipt.update(self.measurement, preview_status='PLAN_READY', authorized=False,
                           config_digest=captured.source.config_digest)
            if self.previous:
                receipt['previous_request_id'] = self.previous.receipt['request_id']
            self.stage = 'report'
            return receipt

        def measured_box(self, scan, deadline, files):
            self.stage = 'pickup_domain'
            # Invalid geometry still confirms identity. DetectLuggage reports the cause.
            feedback = self.arrival.wait(self, deadline)
            files['arrival_feedback.json'] = json.dumps(dict(
                instance_id=feedback.instance_id, generation=feedback.generation,
                stamp_ns=stamp_ns(feedback))).encode()
            self.stage = 'detection'
            box, domain = super().measured_box(scan, deadline, files)
            self.arrival.guard(self, box, domain)
            self.stage = 'pickup_identity'
            files['arrival.json'] = json.dumps(dict(instance_id=domain.instance_id,
                generation=domain.generation, stamp_ns=stamp_ns(domain))).encode()
            self.measurement = self.pickup.bind(self, domain, deadline, files)
            self.measured_domain = domain
            self.stage = 'joints_and_map'
            return box, domain

        def rpc(self, name, service, request, deadline):
            if name == '/joint_operation/prepare':
                self.stage = 'prepare'
                self.pickup.check_owner()
                domain = self.measured_domain
                self.arrival.guard(self, request.detection, domain)
                if (request.generation != domain.generation
                        or request.observation_id != domain.domain_sha256):
                    raise ValueError('MANUAL_PREPARE_IDENTITY_MISMATCH')
            elif name == '/joint_operation/check_prepared':
                self.stage = 'check_prepared'
            return super().rpc(name, service, request, deadline)

    return ManualPreviewPorts
