"""Exact model inputs for the read-only placement prior diagnostics."""
from hashlib import sha256
from pathlib import Path
from typing import NamedTuple
from xml.etree import ElementTree

from luggage_description.deploy_manifest import semantic_srdf_text
from luggage_description.runtime_identity import scene_revision_from_path
from luggage_description.scene_tf_config_utils import (
    load_scene_tf_config, robot_base_frame, urdf_world_base_pose, world_frame,
)
from luggage_description.xacro_robot_with_scene_base import expand_and_patch, format_xyz


class PriorModel(NamedTuple):
    urdf: str
    srdf: str

    @property
    def sha256(self):
        return sha256((self.urdf + self.srdf).encode()).hexdigest()


def installed_model(scene_tf):
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory('luggage_description'))
    xml, _ = expand_and_patch(str(share / 'urdf/elfin_s20_with_camera.urdf.xacro'),
                              config_path=str(scene_tf), xacro_args=[])
    return PriorModel(xml, semantic_srdf_text((share / 'config/S20_with_camera.srdf').read_text()))


def verified_model(scene_tf, expected_sha256, model_dir):
    if model_dir is None:
        model = installed_model(scene_tf)
    else:
        model = PriorModel((model_dir / 'robot.urdf').read_bytes().decode(),
                           (model_dir / 'robot.srdf').read_bytes().decode())
    if model.sha256 != expected_sha256 or not model.urdf.strip() or not model.srdf.strip():
        raise ValueError('robot model differs from capture')

    scene = load_scene_tf_config(scene_tf)
    xyz, rpy = urdf_world_base_pose(scene)
    root = ElementTree.fromstring(model.urdf)
    joints = root.findall("joint[@name='world_base']")
    if len(joints) != 1 or joints[0].get('type') != 'fixed':
        raise ValueError('one fixed world_base joint required')
    base = joints[0]
    parent, child, origin = base.find('parent'), base.find('child'), base.find('origin')
    if (parent is None or parent.get('link') != world_frame(scene)
            or child is None or child.get('link') != robot_base_frame(scene)
            or origin is None or origin.get('xyz') != format_xyz(xyz)
            or origin.get('rpy') != format_xyz(rpy)):
        raise ValueError('robot world_base differs from scene')
    return model


def _tool_free_responses(rows):
    if not any(row['boundary'] in ('prepare_request', 'prepare_response') for row in rows):
        return set()
    pending = 0
    has_tool = False
    responses = []
    tool_free = set()
    for index, row in enumerate(rows):
        kind = row['boundary']
        if kind == 'prepare_request':
            pending += 1
        elif kind == 'collision_request':
            if not pending:
                raise ValueError('captured tool request outside Prepare')
            has_tool = True
        elif kind == 'prepare_response':
            if not pending:
                raise ValueError('unmatched captured Prepare response')
            responses.append(index)
            pending -= 1
            if not pending:
                if not has_tool:
                    tool_free.update(responses)
                responses.clear()
                has_tool = False
    if pending:
        raise ValueError('captured Prepare response required')
    return tool_free


def capture_model(folder, rows, scene_tf, model_dir, sources, *, heading=False):
    """Bind all native boundaries in one selected Prepare span or heading capture."""
    from luggage_msgs.srv import CheckGraspLocalPaths, CheckPlacementToolV2, PreparePlacementPriorV2
    from rclpy.serialization import deserialize_message

    types = {
        'prepare_response': PreparePlacementPriorV2.Response,
        'collision_request': CheckPlacementToolV2.Request,
        'collision_response': CheckPlacementToolV2.Response,
        'collision_local_request': CheckGraspLocalPaths.Request,
        'collision_local_response': CheckGraspLocalPaths.Response,
    }
    revision = scene_revision_from_path(scene_tf)
    identities = set()
    prepared = None
    tools = []
    if heading:
        rows = tuple(rows)
    tool_free = _tool_free_responses(rows) if heading else set()
    for index, row in enumerate(rows):
        kind = row['boundary']
        if kind not in types:
            continue
        path = folder / row['file']
        raw = path.read_bytes()
        sources[str(path.resolve())] = sha256(raw).hexdigest()
        message = deserialize_message(raw, types[kind])
        if kind == 'prepare_response':
            scene = message.surface.identity.scene_revision
            if (index in tool_free and not message.success and message.reason
                    and not message.choices and not message.model_sha256 and not scene):
                continue
            if scene != revision:
                raise ValueError('captured prior scene differs')
            if prepared is None:
                prepared = message
        elif kind == 'collision_request' and (heading or not tools):
            tools.append((path, message))
        identities.add(message.model_sha256)
    if not heading and prepared is None:
        raise ValueError('captured Prepare response required')
    if len(identities) != 1:
        raise ValueError('captured model identities disagree')
    return verified_model(scene_tf, identities.pop(), model_dir), prepared, tools
