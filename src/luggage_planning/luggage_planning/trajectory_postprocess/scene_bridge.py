"""Exact frozen MoveIt geometry for the optional Tesseract optimizers.

Only explicit world/link frames are accepted. Unsupported geometry or ACM
semantics stop the attempt; the caller retains its certified incumbent.
Generated files belong to the bounded worker's temporary directory.
"""
from pathlib import Path
import itertools
import xml.etree.ElementTree as ET

import numpy as np
from luggage_planning.joint_operation.tool_arm_acm_policy import validate_tool_arm_acm
from scipy.spatial.transform import Rotation


def pose_matrix(pose):
    quaternion = np.array([pose.orientation.x, pose.orientation.y,
                           pose.orientation.z, pose.orientation.w])
    if not np.all(np.isfinite(quaternion)) or abs(np.linalg.norm(quaternion)-1.) > 1e-6:
        raise ValueError('POSTPROCESS_INVALID_POSE_QUATERNION')
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    matrix[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    if not np.all(np.isfinite(matrix)):
        raise ValueError('POSTPROCESS_NONFINITE_POSE')
    return matrix


def origin(element, matrix):
    ET.SubElement(element, 'origin', xyz=' '.join(map(str, matrix[:3, 3])),
                  rpy=' '.join(map(str, Rotation.from_matrix(matrix[:3, :3]).as_euler('xyz'))))


def object_geometry(link, obj, directory, prefix):
    if obj.planes or obj.subframe_names:
        raise ValueError('POSTPROCESS_UNSUPPORTED_PLANE_OR_SUBFRAME')
    if len(obj.primitives) != len(obj.primitive_poses) or len(obj.meshes) != len(obj.mesh_poses):
        raise ValueError('POSTPROCESS_INCOMPLETE_GEOMETRY_POSES')
    # ROS distributions with object-level poses compose them before shape poses.
    parent = pose_matrix(obj.pose) if hasattr(obj, 'pose') else np.eye(4)
    for index, (shape, pose) in enumerate(zip(obj.primitives, obj.primitive_poses)):
        collision = ET.SubElement(link, 'collision', name=f'{prefix}_primitive_{index}')
        origin(collision, parent @ pose_matrix(pose))
        geometry = ET.SubElement(collision, 'geometry')
        dimensions = list(shape.dimensions)
        if any(not np.isfinite(x) or x <= 0 for x in dimensions):
            raise ValueError('POSTPROCESS_INVALID_PRIMITIVE_DIMENSIONS')
        if shape.type == shape.BOX and len(dimensions) == 3:
            ET.SubElement(geometry, 'box', size=' '.join(map(str, dimensions)))
        elif shape.type == shape.SPHERE and len(dimensions) == 1:
            ET.SubElement(geometry, 'sphere', radius=str(dimensions[0]))
        elif shape.type == shape.CYLINDER and len(dimensions) == 2:
            ET.SubElement(geometry, 'cylinder', length=str(dimensions[0]), radius=str(dimensions[1]))
        else:
            raise ValueError('POSTPROCESS_UNSUPPORTED_PRIMITIVE')
    for index, (mesh, pose) in enumerate(zip(obj.meshes, obj.mesh_poses)):
        # PLY retains every triangle, including concave ULD surfaces. No hull fit.
        path = directory / f'{prefix}_{index}.ply'
        vertices = [[v.x, v.y, v.z] for v in mesh.vertices]
        faces = [list(t.vertex_indices) for t in mesh.triangles]
        if (not vertices or not faces or not np.all(np.isfinite(vertices))
                or any(len(f) != 3 or min(f) < 0 or max(f) >= len(vertices) for f in faces)):
            raise ValueError('POSTPROCESS_INVALID_TRIANGLE_MESH')
        with path.open('w') as stream:
            stream.write('ply\nformat ascii 1.0\n')
            stream.write(f'element vertex {len(vertices)}\nproperty double x\nproperty double y\nproperty double z\n')
            stream.write(f'element face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n')
            for vertex in vertices:
                stream.write(' '.join(map(str, vertex))+'\n')
            for face in faces:
                stream.write('3 '+' '.join(map(str, face))+'\n')
        collision = ET.SubElement(link, 'collision', name=f'{prefix}_mesh_{index}')
        origin(collision, parent @ pose_matrix(pose))
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'mesh', filename=str(path))


def export_scene(robot_xml, semantic_xml, scene, directory, *, robot_mesh_policy="exact", exact_robot_links=(), decomposition_manifest=""):
    """Return standalone URDF/SRDF and original-id -> generated-link mapping."""
    validate_tool_arm_acm(scene.allowed_collision_matrix)
    from ament_index_python.packages import get_package_share_directory
    if robot_mesh_policy not in ("exact", "convex"):
        raise ValueError("POSTPROCESS_UNKNOWN_ROBOT_MESH_POLICY")
    directory = Path(directory).resolve()
    if scene.is_diff or scene.robot_state.is_diff:
        raise ValueError('POSTPROCESS_FULL_SCENE_REQUIRED')
    if scene.world.octomap.octomap.data:
        raise ValueError('POSTPROCESS_UNSUPPORTED_OCTOMAP')
    robot = ET.fromstring(robot_xml)
    # Tesseract's legacy unversioned URDF parser convexifies collision meshes.
    # Version2 keeps triangle meshes, crucial for the concave ULD opening.
    robot.set('version', '1.0')
    robot.set('tesseract_version', '2')
    semantic = ET.fromstring(semantic_xml)
    links = {link.attrib['name']: link for link in robot.findall('link')}
    if 'world' not in links:
        raise ValueError('POSTPROCESS_WORLD_ROOT_REQUIRED')
    if any(name not in links for name in exact_robot_links):
        raise ValueError("POSTPROCESS_EXACT_ROBOT_LINK_UNKNOWN")
    fixed_joints = {joint.attrib['name'] for joint in robot.findall('joint')
                    if joint.attrib['type'] == 'fixed'}
    # MoveIt accepts fixed joints in a group; Tesseract's joint-group subtree
    # builder expects degrees of freedom only. This changes no active variable.
    for group in semantic.findall('group'):
        for joint in list(group.findall('joint')):
            if joint.attrib['name'] in fixed_joints:
                group.remove(joint)
    for link in links.values():
        for visual in list(link.findall('visual')):
            link.remove(visual)
    kept_meshes = {id(mesh) for name in exact_robot_links for mesh in links[name].findall('collision/geometry/mesh')}
    for mesh in robot.findall('.//mesh'):
        name = mesh.attrib['filename']
        if name.startswith('package://'):
            package, relative = name[len('package://'):].split('/', 1)
            name = str(Path(get_package_share_directory(package))/relative)
        elif name.startswith('file://'):
            name = name[7:]
        mesh.set('filename', str(Path(name).resolve(strict=True)))
        # Only original robot meshes: world and attached objects are appended
        # below and retain exact geometry. Hulls are proposal-only overbounds.
        if robot_mesh_policy == 'convex' and id(mesh) not in kept_meshes:
            mesh.tag='convex_mesh'
            mesh.set('convert','true')
    if decomposition_manifest:
        from .proposal_decomposition import apply_assets
        apply_assets(robot,decomposition_manifest,exact_robot_links=exact_robot_links)
    mapping = {name: name for name in links}
    objects = [(obj, 'world') for obj in scene.world.collision_objects]
    objects += [(attached.object, attached.link_name)
                for attached in scene.robot_state.attached_collision_objects]
    for index, (obj, parent) in enumerate(objects):
        if obj.operation != obj.ADD or parent not in links or obj.header.frame_id != parent:
            raise ValueError('POSTPROCESS_UNSUPPORTED_OBJECT_FRAME_OR_OPERATION')
        if not obj.id or obj.id in mapping:
            raise ValueError('POSTPROCESS_DUPLICATE_OBJECT_ID')
        name = f'postprocess_object_{index}'
        if name in links:
            raise ValueError('POSTPROCESS_GENERATED_LINK_CONFLICT')
        mapping[obj.id] = name
        link = ET.SubElement(robot, 'link', name=name)
        object_geometry(link, obj, directory, name)
        joint = ET.SubElement(robot, 'joint', name=name+'_fixed', type='fixed')
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=name)
    # Use the frozen ACM, not a different SRDF default self-collision policy.
    for disabled in list(semantic.findall('disable_collisions')):
        semantic.remove(disabled)
    acm = scene.allowed_collision_matrix
    if len(acm.entry_names) != len(acm.entry_values) or any(
            len(row.enabled) != len(acm.entry_names) for row in acm.entry_values):
        raise ValueError('POSTPROCESS_INVALID_ACM')
    if (len(set(acm.entry_names)) != len(acm.entry_names)
            or len(acm.default_entry_names) != len(acm.default_entry_values)
            or len(set(acm.default_entry_names)) != len(acm.default_entry_names)
            or any(acm.entry_values[i].enabled[j] != acm.entry_values[j].enabled[i]
                   for i in range(len(acm.entry_names)) for j in range(i))):
        raise ValueError('POSTPROCESS_INVALID_ACM')
    indices = {name: i for i, name in enumerate(acm.entry_names)}
    defaults = dict(zip(acm.default_entry_names, acm.default_entry_values))
    touch = {frozenset((a.object.id, link)) for a in scene.robot_state.attached_collision_objects
             for link in a.touch_links}
    for first, second in itertools.combinations(mapping, 2):
        if first in indices and second in indices:
            allowed = acm.entry_values[indices[first]].enabled[indices[second]]
        else:
            values = [defaults[x] for x in (first, second) if x in defaults]
            allowed = bool(values) and all(values)
        if allowed or frozenset((first, second)) in touch:
            ET.SubElement(semantic, 'disable_collisions', link1=mapping[first],
                          link2=mapping[second], reason='FrozenMoveItACM')
    return ET.tostring(robot, encoding='unicode'), ET.tostring(semantic, encoding='unicode'), mapping


def tesseract_scene(robot_xml, semantic_xml, scene, directory, *, contact_manager="bullet", robot_mesh_policy="exact", continuous=False, exact_robot_links=(), decomposition_manifest=""):
    if contact_manager not in ("bullet", "fcl"):
        raise ValueError("POSTPROCESS_UNKNOWN_CONTACT_MANAGER")
    if decomposition_manifest and contact_manager != "bullet":
        raise ValueError("POSTPROCESS_DECOMPOSITION_REQUIRES_BULLET")
    from tesseract_robotics.tesseract_common import GeneralResourceLocator
    from tesseract_robotics.tesseract_environment import Environment
    # Installed FCL0.5.1 returned an invalid positive distance for a known
    # sphere/concave-wall penetration. Until qualified, refuse mesh scenes.
    has_object_mesh = any(obj.meshes for obj in scene.world.collision_objects) or any(
        attached.object.meshes for attached in scene.robot_state.attached_collision_objects)
    has_exact_robot_mesh = (robot_mesh_policy == 'exact' or bool(exact_robot_links)) and bool(
        ET.fromstring(robot_xml).findall('.//collision/geometry/mesh'))
    if contact_manager == 'fcl' and (has_object_mesh or has_exact_robot_mesh):
        raise ValueError('POSTPROCESS_FCL_MESH_UNQUALIFIED')
    robot, semantic, mapping = export_scene(robot_xml, semantic_xml, scene, directory, robot_mesh_policy=robot_mesh_policy, exact_robot_links=exact_robot_links, decomposition_manifest=decomposition_manifest)
    plugins = Path(directory)/'contact_plugins.yaml'
    plugin_text='''contact_manager_plugins:
  search_libraries:
    - tesseract_collision_bullet_factories
  discrete_plugins:
    default: BulletDiscreteBVHManager
    plugins:
      BulletDiscreteBVHManager:
        class: BulletDiscreteBVHManagerFactory
'''
    if contact_manager == 'fcl':
        plugin_text=plugin_text.replace('tesseract_collision_bullet_factories','tesseract_collision_fcl_factories').replace('BulletDiscreteBVH','FCLDiscreteBVH')
    if continuous:
        if contact_manager != 'bullet':
            raise ValueError('POSTPROCESS_CONTINUOUS_REQUIRES_BULLET')
        plugin_text += """  continuous_plugins:
    default: BulletCastBVHManager
    plugins:
      BulletCastBVHManager:
        class: BulletCastBVHManagerFactory
"""
    plugins.write_text(plugin_text)
    semantic_root = ET.fromstring(semantic)
    for previous in list(semantic_root.findall('contact_managers_plugin_config')):
        semantic_root.remove(previous)
    ET.SubElement(semantic_root, 'contact_managers_plugin_config', filename=str(plugins))
    semantic = ET.tostring(semantic_root, encoding='unicode')
    locator = GeneralResourceLocator()
    environment = Environment()
    if not environment.init(robot, semantic, locator):
        raise ValueError('POSTPROCESS_TESSERACT_SCENE_INIT_FAILED')
    # SWIG does not own referenced objects: callers must retain this whole tuple.
    return environment, locator, mapping
