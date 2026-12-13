"""Installed Atlas loading with a byte-verified frozen controller resolver."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from connection_backend_replay import payload


def probe(inputs, overlay, output):
    from scipy.spatial.transform import Rotation
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_planning.joint_operation.atlas import load_operation_atlas
    from luggage_description.atlas_model_identity import atlas_model_identity
    from luggage_planning.joint_operation.atlas_qualification import package_resource

    manifest = json.loads((inputs / 'manifest.json').read_text())
    launch = json.loads(payload(inputs, manifest['launch']))
    urdf, srdf = (payload(inputs, manifest[key]).decode() for key in ('urdf', 'srdf'))
    atlas = launch['operation_atlas']['parameters']
    xyz, rpy = world_transform(load_scene_tf_config(atlas['atlas_scene_tf_config']), 'container_link')
    transform = Transform(tuple(xyz), tuple(Rotation.from_euler('xyz', rpy).as_quat()))
    record = json.loads(Path(atlas['atlas_qualification_file']).read_text())
    controllers = [Path(e.text).resolve(strict=True) for e in ET.fromstring(urdf).iter('parameters')]
    if len(controllers) != 1:
        raise ValueError('single frozen controller reference required')
    controller = controllers[0]
    expected = next(r for r in record['atlas_model_identity']['resources']
                    if r['package'] == 'elfin_control' and r['path'] == 'config/elfin_controllers_sim.yaml')
    actual_sha = hashlib.sha256(controller.read_bytes()).hexdigest()
    if actual_sha != expected['sha256']:
        raise ValueError('frozen controller contents do not match qualified record')
    rows = []

    def attempt(label):
        try:
            reader = load_operation_atlas(atlas['atlas_npz'], atlas['atlas_yaml'],
                atlas['atlas_qualification_file'], atlas['atlas_scene_tf_config'],
                robot_description=urdf, robot_description_semantic=srdf,
                model_sha256=manifest['model_sha256'], scene_revision=launch['scene_revision'],
                world_from_container=transform)
            rows.append(dict(variant=label, accepted=True, reason=reader.reason,
                identity=atlas_model_identity(urdf, srdf, package_resource)))
        except Exception as error:
            rows.append(dict(variant=label, accepted=False, reason=type(error).__name__ + ':' + str(error)))

    before = os.environ.get('AMENT_PREFIX_PATH', '')
    attempt('A0_original_resolver')
    share = overlay / 'share'
    marker = share / 'ament_index/resource_index/packages/elfin_control'
    marker.parent.mkdir(parents=True, exist_ok=True)
    marker.write_text('')
    target = share / 'elfin_control'
    if not target.exists():
        target.symlink_to(controller.parent.parent, target_is_directory=True)
    if target.resolve() != controller.parent.parent:
        raise ValueError('overlay collision')
    os.environ['AMENT_PREFIX_PATH'] = str(overlay) + ':' + before
    try:
        attempt('A1_frozen_controller_resolver')
    finally:
        os.environ['AMENT_PREFIX_PATH'] = before
    result = dict(scope='installed Atlas loader; no bypass or input XML mutation',
                  source_input_sha256=hashlib.sha256((inputs/'manifest.json').read_bytes()).hexdigest(),
                  controller=str(controller), controller_sha256=actual_sha,
                  overlay=str(overlay), attempts=rows,
                  source_files_unchanged=True, execution_authorized=False)
    output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({**result, 'attempts': [{k:v for k,v in r.items() if k != 'identity'} for r in rows]}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', type=Path, required=True)
    parser.add_argument('--overlay', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise ValueError('preserve prior probe')
    probe(args.inputs, args.overlay, args.output)
