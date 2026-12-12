"""Validate whole-leg queries and turn peer timed proposals into raw joint rows."""
from functools import lru_cache
import json
import math
from xml.etree import ElementTree

from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.tool_arm_acm_policy import validate_tool_arm_acm
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation

from .curobo_peer import BINDING_SHA, NATIVE_SHA
from .evidence import sha256


JOINTS = list(OPERATION_JOINTS)
TOUCH = {'suction_panel', 'suction_contact_frame'}


def _number(x):
    return type(x) in (int, float) and math.isfinite(x)


def _vector(row, count):
    if not isinstance(row, list) or len(row) != count or not all(map(_number, row)):
        raise ValueError('CUROBO_NUMERIC_VECTOR')
    return row


def _opening_section(opening, base_from_world):
    pose = opening['world_from_opening']
    t = _vector(pose['translation'], 3)
    quat = _vector(pose['quaternion_xyzw'], 4)
    lower = _vector(opening['lower_uv'], 2)
    upper = _vector(opening['upper_uv'], 2)
    if abs(math.hypot(*quat) - 1.) > 1e-6 or any(a >= b for a, b in zip(lower, upper)):
        raise ValueError('CUROBO_INVALID_OPENING')
    # The peer encodes base_from_world as [x,y,z,w,qx,qy,qz].
    base = Rotation.from_quat([*base_from_world[4:], base_from_world[3]])
    return dict(origin_base=(base.apply(t) + base_from_world[:3]).tolist(),
                axes_base=(base * Rotation.from_quat(quat)).as_matrix().tolist(),
                lower_uv=lower, upper_uv=upper)


def _unique_fields(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError('CUROBO_DUPLICATE_FIELD')
    return obj


class ProposalAdapter:
    def __init__(self, peer):
        self.peer = peer
        root = ElementTree.fromstring(peer.xml)
        limits = [root.find(f"joint[@name='{name}']/limit") for name in JOINTS]
        self.bounds = [(float(x.get('lower')), float(x.get('upper'))) for x in limits]
        self.links = {x.get('name') for x in root.findall('link')}
        self.convert = lru_cache(maxsize=2)(self._convert)
        self.seen = set()

    def _convert(self, phase, cdr):
        scene = deserialize_message(cdr, PlanningScene)
        validate_tool_arm_acm(scene.allowed_collision_matrix)
        if phase == 'align':
            return self.peer.scene.convert_alignment_scene(scene, self.peer.xml)
        result = self.peer.scene.convert_carry_scene(scene, self.peer.xml)
        payload = result['payload']
        if (payload['link'] != 'suction_contact_frame' or payload['id'] in self.links
                or len(payload['touch_links']) != 2 or set(payload['touch_links']) != TOUCH):
            raise ValueError('CUROBO_INVALID_PAYLOAD')
        return result

    def _joints(self, row):
        if any(not a <= q <= b for q, (a, b) in zip(_vector(row, 6), self.bounds)):
            raise ValueError('CUROBO_JOINT_LIMIT')
        return row

    def request(self, metadata, cdr, identity, outer):
        query = json.loads(metadata.decode(), object_pairs_hook=_unique_fields)
        phase = query['phase']
        nonce = query['query_id']
        deadline = query['deadline_monotonic']
        if (type(query['version']) is not int or query['version'] != 1 or phase not in ('align', 'carry')
                or not isinstance(nonce, str) or not nonce or nonce in self.seen
                or not isinstance(query['request_id'], str) or not query['request_id']
                or query['request_id'] != outer['request_id'] or not _number(deadline)
                or query['joint_names'] != JOINTS or query['scene_sha256'] != sha256(cdr)
                or query['model_sha256'] != NATIVE_SHA or outer['model_sha256'] != NATIVE_SHA
                or query['motion_binding_sha256'] != BINDING_SHA
                or outer['motion_binding_sha256'] != BINDING_SHA or outer['motion_backend'] != 'curobo'):
            raise ValueError('CUROBO_INVALID_QUERY')
        self.seen.add(nonce)
        start, goal = self._joints(query['start']), self._joints(query['goal'])
        guides = query['guides']
        if not isinstance(guides, list) or (phase == 'align' and guides):
            raise ValueError('CUROBO_INVALID_GUIDES')
        for row in guides:
            self._joints(row)
        scene = self.convert(phase, cdr)
        section = _opening_section(query['opening'], scene['base_from_world'])
        payloads = {box.get('pickup_object_id') or box['id'] for box in outer['boxes']}
        request = self.peer.port.worker_request(scene, start, goal, identity=identity,
                                                robot_config=self.peer.robot_config, model=self.peer.binding)
        request.update(phase=phase, deadline_monotonic=deadline)
        if phase == 'align':
            if payloads.isdisjoint(scene['world']['cuboid']):
                raise ValueError('CUROBO_MISSING_PICKUP')
            request['allowed_world_contacts'] = [
                p for p in scene['allowed_world_contacts'] if p == ['elfin_base', 'robot_pedestal']]
        else:
            if scene['payload']['id'] not in payloads:
                raise ValueError('CUROBO_UNEXPECTED_PAYLOAD')
            request.update(guide_seeds=[[start, *guides, goal]],
                           use_upright_roadmap=True, opening_section=section,
                           max_tilt_rad=self.peer.port.DEFAULT_CARRY_TILT_RAD)
        return request

    def response(self, request, result):
        if (result['identity'] != request['identity'] or result['joint_names'] != JOINTS
                or type(result['success']) is not bool or not isinstance(result['points'], list)
                or not isinstance(result['reason'], str)):
            raise ValueError('CUROBO_INVALID_WORKER_RESPONSE')
        proposal = self.peer.port.decode_proposal(result, request['start'], request['goal'])
        positions = []
        if not proposal.success and result['points']:
            raise ValueError('CUROBO_DENIAL_HAS_PATH')
        for knot in result['points']:
            _vector(knot['velocities'], 6)
            _vector(knot['accelerations'], 6)
            positions.append(self._joints(knot['positions']))
        return dict(identity=request['identity'], joint_names=JOINTS, success=proposal.success,
                    reason=proposal.reason.encode()[:4096].decode(errors='ignore'), positions=positions)
