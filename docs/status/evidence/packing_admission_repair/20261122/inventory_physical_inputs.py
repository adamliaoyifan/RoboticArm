#!/usr/bin/env python3
"""Bounded read-only inventory, not metrology qualification or new acquisition."""
import datetime
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tarfile
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parent


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    roots = ['docs/status', 'docs/architecture', 'src/luggage_description/config', 'deployment_ws']
    command = ['rg', '--files', '--hidden', '--no-ignore', *roots]
    result = subprocess.run(command, capture_output=True, text=True, check=True)
    pattern = re.compile(r'(metrology|empty[-_]floor|hand[-_]eye|calibration|survey)', re.I)
    matches = [Path(name) for name in result.stdout.splitlines()
               if pattern.search(Path(name).name) and Path(name).suffix.lower()
               in {'.json', '.yaml', '.yml', '.csv', '.md', '.txt', '.npz'}]
    matched = [dict(path=str(path), sha256=sha(path)) for path in matches]
    # These names are leads only. The matching release-workload configs are not
    # physical sensor calibration, regardless of the word 'calibration'.
    frozen_path = Path('src/luggage_perception/config/livox_d555_table_icp_frozen.yaml')
    frozen = yaml.safe_load(frozen_path.read_text())
    model_path = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1/runtime/robot.urdf')
    robot = ET.parse(model_path).getroot()
    joints = {(j.find('parent').get('link'), j.find('child').get('link')): j
              for j in robot.findall('joint')}
    matched_joints = []
    for parent, child, key in [
        ('elfin_end_link', 'suction_panel', 'elfin_end_link_to_suction_panel'),
        ('suction_panel', 'eef_mount_adapter', 'suction_panel_to_eef_mount_adapter'),
        ('eef_mount_adapter', 'mid360_mount_frame', 'eef_mount_adapter_to_mid360_mount_frame'),
        ('mid360_mount_frame', 'livox_frame', 'mid360_mount_frame_to_livox_frame'),
        ('eef_mount_adapter', 'camera_link', 'eef_mount_adapter_to_camera_link')]:
        joint = joints[(parent, child)]
        assert joint.get('type') == 'fixed'
        origin = joint.find('origin')
        actual = {axis: [float(v) for v in origin.get(axis).split()] for axis in ('xyz', 'rpy')}
        assert actual == {axis: frozen['joints'][key][axis] for axis in ('xyz', 'rpy')}
        matched_joints.append(dict(parent=parent, child=child, **actual))
    identity = joints[('camera_link', 'd555_link')]
    assert identity.get('type') == 'fixed'
    assert all(float(v) == 0. for axis in ('xyz', 'rpy') for v in identity.find('origin').get(axis).split())
    old_hb = Path('docs/status/evidence/d555_bringup/20260908_2036_hb3')
    external = Path('/home/adamliao/work/robotarm_bags')
    raw_calibration = external/'calib_out/record_site_pendant_20260911_220406_xy_balanced_urdf'
    pack = external/'orin_perception_pack_20260921'
    archives = []
    for path in sorted(pack.glob('*.tar.gz')):
        with tarfile.open(path, 'r:gz') as stream:
            names = stream.getnames()
        archives.append(dict(path=str(path), sha256=sha(path), member_names=names,
            measurement_extensions=[n for n in names if Path(n).suffix.lower()
                                    in {'.db3', '.mcap', '.pcd', '.ply', '.npz', '.bag', '.csv'}]))
    references = [Path('docs/architecture/eef_sensor_frames.md'), frozen_path, model_path,
        Path('docs/archive/plans/calibration_d555/d555_handeye_calibration.md'), pack/'INDEX.md']
    output = dict(audit_revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
        completed_at=datetime.datetime.now(datetime.timezone.utc).isoformat(), command=command,
        search_scope='basename discovery including ignored evidence; not exhaustive semantic search or external-host inventory',
        matching_files=matched,
        canonical_calibration=dict(path=str(frozen_path), sha256=sha(frozen_path),
            revision=frozen['revision'], status=frozen['status'], locked=frozen['locked'],
            applied_to_urdf=frozen['applied_to_urdf'], bag=frozen['bag'],
            meaning='historical D555/Livox table-patch relative alignment; not current ULD floor metrology',
            archived_g11_model_sha256=sha(model_path), exact_direct_joint_matches=matched_joints,
            camera_link_to_d555_identity=True,
            physical_uncertainty_bound='not established by this inventory'),
        referenced_raw_data=[dict(path=str(p), exists=p.exists()) for p in (old_hb, raw_calibration)],
        external_root=dict(path=str(external), exists=external.exists(),
            children=sorted(p.name for p in external.iterdir()) if external.is_dir() else []),
        available_pack_files=sorted(str(p.relative_to(pack)) for p in pack.rglob('*') if p.is_file()),
        archives=archives, references={str(p): sha(p) for p in references},
        conclusion='existing frozen extrinsics present and model-matched; no qualifying independent current ULD floor/empty-scene evidence found in the inspected inputs',
        physical_source='unknown', measured_empty_floor='not_evaluated',
        new_sensor_acquisitions=0, new_admission_calls=0, new_native_plan_calls=0,
        safety_policy_changes=0, full_goal_complete=False)
    (ROOT/'PHYSICAL_INPUT_INVENTORY.json').write_text(json.dumps(output, indent=2, allow_nan=False)+'\n')
    print(json.dumps(dict(matching_files=len(matched), calibration_revision=frozen['revision'],
        direct_fixed_joint_matches=len(matched_joints), raw_paths_exist=[p.exists() for p in (old_hb, raw_calibration)],
        external_archives=len(archives), physical_source='unknown')))


if __name__ == '__main__':
    main()
