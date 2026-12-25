"""Check installed sim observation poses and S20 FK offline. No motion or certification."""
import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from . import drop


def transform(xyz, rpy):
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    pose[:3, 3] = xyz
    return pose


def scene_frames(scene):
    def pose(row):
        return transform(row['translation'], row['rotation_rpy'])

    base = scene['pedestal']
    base_tf = pose(base) @ transform([0, 0, base['size'][2]], scene['robot']['rotation_rpy'])
    container, = [r for r in scene['static_transforms']
                  if (r['parent'], r['child']) == ('world', 'container_link')]
    uld = pose(container)
    geometry = scene['container']
    inner = geometry['inner']
    floor, roof = inner['floor_z'], inner['ceiling_z']
    door = max(point[2] for point in geometry['opening']['aperture']['corners'])
    if (not base['enabled'] or scene['world_frame'] != 'world'
            or (floor, door, roof) != (.53, 2.009, 2.117)
            or not np.allclose(uld[:3, 2], [0, 0, 1], atol=1e-9)):
        raise ValueError('incorrect height datum or cell axes')
    platform = scene['pickup_platform']
    return dict(container_link=uld, elfin_base_link=base_tf, pickup_platform_link=pose(platform))


def compare_fk(expected, observed):
    if expected.keys() != observed.keys():
        raise ValueError('different FK links')
    errors = {}
    for name, target in expected.items():
        actual = observed[name]
        translation = np.linalg.norm(target[:3, 3]-actual[:3, 3])
        rotation = np.linalg.norm(target[:3, :3]-actual[:3, :3])
        if not (translation <= 1e-6 and rotation <= 2e-6):
            raise ValueError(f'FK frame mismatch {name}: {translation}, {rotation}')
        errors[name] = [float(translation), float(rotation)]
    return errors


def project(camera, target, intrinsics):
    x, y, z = camera[:3, :3].T @ (target[:3]-camera[:3, 3])
    if z <= 0:
        return None
    fx, fy, cx, cy = intrinsics
    return [float(fx*x/z+cx), float(fy*y/z+cy), float(z)]


def preflight(prefix, out, pose_file=None, *, assets):
    from luggage_description.runtime_identity import scene_revision_from_path, sha256_text
    from luggage_newton.assets import SCENE_URDF, require_release
    from luggage_planning.deploy.site_pose_schema import validate_site_poses, SIM_SITE_POSE_SCHEMA
    from luggage_planning.motion.offline_ik import Urdf, JOINTS

    release = require_release(assets)
    calibration = ET.parse(assets / SCENE_URDF)
    camera, = calibration.findall(".//sensor[@name='d435']/camera")
    intrinsics = [float(camera.findtext('lens/intrinsics/'+k)) for k in ('fx','fy','cx','cy')]
    share = prefix/'share/luggage_description'
    config = share/'config'
    scene_path = config/'scene_tf_deploy_update.yaml'
    scene = yaml.safe_load(scene_path.read_bytes())
    frames = scene_frames(scene)
    pose_file = pose_file or config/'robot_poses.sim_deploy_update.yaml'
    poses = yaml.safe_load(pose_file.read_bytes())
    raw = (config/'S20_with_camera.srdf').read_text()
    runtime = raw.replace('name="elfin_s20_with_camera"', 'name="S20"', 1)
    revision = scene_revision_from_path(scene_path)
    joints = {label: item['values'] for label, item in poses['poses'].items()}
    initial = joints['pickup_observe_sim']
    command = [str(prefix/'lib/luggage_description/xacro_robot_with_scene_base'),
               str(share/'urdf/elfin_s20_with_camera.urdf.xacro'), str(scene_path),
               'hardware_plugin:=luggage_newton/Arm',
               *(f'initial_joint{i}:={v:.6f}' for i, v in enumerate(initial, 1))]
    xml = subprocess.check_output(command, text=True)
    validation = validate_site_poses(poses, expected_scene_revision=revision,
                                     expected_urdf_sha256=sha256_text(xml),
                                     expected_joint_names=JOINTS, schema=SIM_SITE_POSE_SCHEMA,
                                     expected_srdf_sha256=sha256_text(runtime))
    arm = Urdf(xml)
    if arm.root.get('name') != ET.fromstring(runtime).get('name'):
        raise ValueError('SRDF robot mismatch')
    fixed = arm.tcp(initial, arm.path_to('elfin_base_link'))
    if not np.allclose(fixed, frames['elfin_base_link'], atol=5e-6, rtol=0):
        raise ValueError('scene base or units mismatch')
    for name, values in joints.items():
        if not all(lo <= v <= hi for (lo, hi), v in zip(arm.joint_limits(), values, strict=True)):
            raise ValueError(f'invalid joints for {name}')
    out.mkdir()
    (out/'scene.urdf').write_text(xml)
    (out/'scene.srdf').write_text(runtime)
    drop.save(out/'joints.json', joints)
    with (out/'fk.log').open('x') as log:
        subprocess.run([str(drop.PYTHON), '-I', str(Path(__file__).with_name('cell_fk.py')), str(out)],
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    fk = json.loads((out/'base_fk.json').read_bytes())
    if fk.keys() != joints.keys():
        raise ValueError('missing pose')
    links = {link.get('name') for link in arm.root.findall('link')} - {'world'}
    platform = scene['pickup_platform']
    nominal_top = frames['pickup_platform_link'] @ [0, 0, platform['size'][2]+.25, 1.]
    portal, = [r for r in scene['static_transforms'] if r['child'] == 'container_opening_frame']
    opening = frames['container_link'] @ [*portal['translation'], 1.]
    results = {}
    for label, values in joints.items():
        reference = {k: arm.tcp(values, arm.path_to(k)) for k in links}
        observed = {k: fixed @ np.asarray(v) for k, v in fk[label].items()}
        errors = compare_fk(reference, observed)
        optical = observed['camera_depth_optical_frame']
        results[label] = dict(errors=errors, nominal_top_uvz=project(optical, nominal_top, intrinsics),
                              portal_uvz=project(optical, opening, intrinsics),
                              world_from_link={k: v.tolist() for k, v in observed.items()})
    report = dict(scope='static FK diagnostic only', scene_revision=revision, assets_sha256=release,
                  scene_sha256=sha256_text(scene_path.read_bytes()), poses_sha256=sha256_text(pose_file.read_bytes()),
                  srdf_source_sha256=sha256_text(raw), srdf_runtime_sha256=sha256_text(runtime),
                  urdf_sha256=sha256_text(xml), command=command, validation=validation, views=results,
                  frames={k: v.tolist() for k, v in frames.items()})
    drop.save(out/'report.json', report)
    return validation


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('description_prefix', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--pose-file', type=Path)
    parser.add_argument('--newton-assets', type=Path, required=True)
    args = parser.parse_args()
    result = preflight(args.description_prefix.resolve(), args.output.resolve(), args.pose_file,
                       assets=args.newton_assets.resolve())
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result['ok'] else 1)
