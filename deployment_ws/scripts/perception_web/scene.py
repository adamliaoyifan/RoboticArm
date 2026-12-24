"""Display-only S20 forward kinematics and local simulation visuals."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from luggage_description import scene_tf_config_utils as scene
from luggage_description.scene_mesh_utils import container_visual_mesh_path

ROOT = Path(__file__).resolve().parents[3]


def values(element, key, default='0 0 0'):
    return np.fromstring(element.get(key, default) if element is not None else default, sep=' ')


def pose(xyz, rpy):
    result = np.eye(4)
    result[:3, 3] = xyz
    for axis, angle in reversed(list(zip(np.eye(3), rpy))):
        result[:3, :3] = result[:3, :3] @ cv2.Rodrigues(axis * angle)[0]
    return result


def origin(element):
    item = element.find('origin')
    return pose(values(item, 'xyz'), values(item, 'rpy'))


def stl(path, scale, pitch):
    """Cluster vertices for display only. Never feed this mesh to planning."""
    dtype = [('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')]
    with path.open('rb') as f:
        f.seek(80)
        count = int.from_bytes(f.read(4), 'little')
        if path.stat().st_size != 84 + 50 * count:
            raise ValueError(f'Expected binary STL: {path.name}')
        vertices = np.fromfile(f, dtype=dtype)['vertices'].reshape(-1, 3) * scale
    keys = np.rint(vertices / pitch).astype('i4')
    _, first, inverse = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    faces = inverse.reshape(-1, 3)
    keep = (faces != np.roll(faces, 1, axis=1)).all(1)
    return vertices[first[faces[keep]]]


def box(size):
    corners = np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)]) * size / 2
    quads = np.array([[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]])
    return corners[quads[:, [[0,1,2],[0,2,3]]]].reshape(-1,3,3)


def share(package):
    return Path(get_package_share_directory(package))


def ordered_angles(msg, names):
    if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
        raise ValueError('关节名称重复或缺少位置')
    positions = dict(zip(msg.name, msg.position))
    if not all(name in positions and np.isfinite(positions[name]) for name in names):
        raise ValueError('等待完整六轴角度')
    return [positions[name] for name in names]


class Scene:
    def __init__(self, path, config):
        helper = Path(get_package_prefix('luggage_description')) / 'lib/luggage_description/xacro_robot_with_scene_base'
        model = share('luggage_description') / 'urdf/elfin_s20_with_camera.urdf.xacro'
        robot = ET.fromstring(subprocess.check_output([helper, model, path.resolve()], timeout=12))
        self.chain = []
        self.names = []
        for joint in robot.findall('joint'):
            name = joint.get('name')
            axis = None
            if joint.get('type') == 'revolute':
                self.names.append(name)
                axis = values(joint.find('axis'), 'xyz')
            elif joint.get('type') != 'fixed':
                raise ValueError(f'Unsupported joint {name}')
            self.chain.append((joint.find('parent').get('link'), joint.find('child').get('link'),
                               origin(joint), name, axis))
        srdf = ET.parse(share('elfin_moveit_config')/'config/S20.srdf')
        home = srdf.find("group_state[@name='home']")
        self.home = [float(home.find(f"joint[@name='{name}']").get('value')) for name in self.names]
        self.container = pose(*scene.origin_in_world(config))
        self.aperture = np.array(scene.container_opening_aperture_corners_in_container(config))
        self.hull = np.array(scene.container_inner_hull_edges_in_container(config))
        self.base = pose(*scene.robot_base_in_world(config))
        self.parts = []
        self.binary = bytearray()
        for link in robot.findall('link'):
            name = link.get('name')
            for visual in link.findall('visual'):
                geom = visual.find('geometry')[0]
                if geom.tag == 'mesh':
                    package, rel = geom.get('filename').removeprefix('package://').split('/', 1)
                    triangles = stl(share(package)/rel, values(geom, 'scale', '1 1 1'), .004)
                elif geom.tag == 'box':
                    triangles = box(values(geom, 'size'))
                else:
                    raise ValueError(geom.tag)
                self.add(name, triangles, origin(visual))
        pedestal = scene.pedestal_config(config)
        if pedestal['enabled']:
            center = np.eye(4)
            center[2,3] = pedestal['size'][2]/2
            self.add('pedestal', box(np.array(pedestal['size'])),
                     pose(*scene.pedestal_in_world(config)) @ center)
        uld = scene.gazebo_container_model(config)
        path_stl = Path(container_visual_mesh_path(config))
        self.add('container_link', stl(path_stl, 1., .009), np.eye(4))
        relative, rpy = scene.container_in_base_link(config)
        self.meta = dict(parts=self.parts, names=self.names, model=uld, config=path.name,
                         xyz=relative, rpy=np.degrees(rpy).tolist(), home=self.home,
                         opening=scene.container_opening_target_point(config),
                         aperture=self.aperture.tolist(), hull=self.hull.tolist())

    def add(self, name, triangles, matrix):
        transformed = triangles @ matrix[:3,:3].T + matrix[:3,3]
        self.parts.append([name, transformed.size])
        self.binary.extend(transformed.astype('<f4').tobytes())

    def matrices(self, angles):
        joints = dict(zip(self.names, angles))
        frames = {'world':np.eye(4), 'pedestal':np.eye(4), 'container_link':self.container}
        for parent, child, offset, name, axis in self.chain:
            frame = frames[parent] @ offset
            if axis is not None:
                frame[:3,:3] = frame[:3,:3] @ cv2.Rodrigues(axis * joints[name])[0]
            frames[child] = frame
        return frames

    def state(self, angles):
        frames = self.matrices(angles)
        tcp = frames['suction_contact_frame'][:,3]
        return dict(angles=np.degrees(angles).tolist(),
                    tcp=(np.linalg.inv(self.container) @ tcp)[:3].tolist(),
                    matrices={name:matrix[:3].ravel().tolist() for name,matrix in frames.items()})


def project_opening(image, corners, info):
    """Project the four aperture edges from color optical coordinates in metres."""
    if image.shape[:2] != (info.height, info.width) or min(info.k[0], info.k[4]) <= 0:
        raise ValueError('相机内参与图像不匹配')
    if info.distortion_model not in ('plumb_bob', 'rational_polynomial', ''):
        raise ValueError('不支持该相机畸变模型')
    out = image.copy()
    visible = 0
    for a, b in zip(corners, np.roll(corners, -1, axis=0)):
        if max(a[2], b[2]) < .03:
            continue
        if a[2] > b[2]:
            a,b = b,a
        if a[2] < .03:
            a = a + (b-a)*(.03-a[2])/(b[2]-a[2])
        uv, _ = cv2.projectPoints(np.array([a,b], dtype=float), np.zeros(3), np.zeros(3),
                                  np.array(info.k).reshape(3,3), np.asarray(info.d))
        start, end = np.clip(uv[:,0], -1e6, 1e6).astype(int)
        hit, p, q = cv2.clipLine((0,0,info.width,info.height), tuple(start), tuple(end))
        if hit:
            cv2.line(out, p, q, (54,226,255), 2, cv2.LINE_AA)
            visible += 1
    return out, visible
