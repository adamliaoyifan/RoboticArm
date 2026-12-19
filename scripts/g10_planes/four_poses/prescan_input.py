"""R1948 and two archived detections. No node initialization or runtime clients."""
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import yaml
from rclpy.serialization import deserialize_message
from luggage_msgs.msg import DetectionFrame
from scipy.spatial.transform import Rotation
from luggage_description import scene_tf_config_utils as scene
from luggage_planning.placement_prior.contracts import Transform

PRIMARY = Path(os.getenv('PRIMARY', Path.home()/'RoboticArm-master'))
ARCHIVE = Path(os.getenv('ARCHIVE', PRIMARY/'docs/status/evidence/g7-placement-view/dev-0819/final-g7/g7-live/f06a')).resolve()
ORIGINAL = Path(os.getenv('ORIGINAL', Path.home()/'robotarm_bags/g10-prescan-20261215-1759')).resolve()
INPUT, D = ARCHIVE/'input', ARCHIVE/'candidate'
INVENTORY = 'd5b8ad6f489bb285fdda0fb7270bdca6f98c15ee70d450a9adf0ab1e7d619981'


def load():
    from g10_planes.f03b.snapshot import restore

    if sha256((ARCHIVE/'SHA256SUMS').read_bytes()).hexdigest() != INVENTORY:
        raise ValueError('Unexpected F06A manifest')
    for folder in (ARCHIVE, ORIGINAL):
        subprocess.run(['sha256sum', '--quiet', '-c', 'SHA256SUMS'], cwd=folder, check=True)
    if (INPUT/'map.checkpoint').read_bytes() != (ORIGINAL/'map.checkpoint').read_bytes():
        raise ValueError('Wrong checkpoint')
    # The F03B native loader writes two files relative to its working directory.
    parent = Path.cwd()
    with TemporaryDirectory() as tmp:
        try:
            os.chdir(tmp)
            snapshot, surface = restore(ORIGINAL, ARCHIVE/'restore')
            if Path('native.bin').read_bytes() != (D/'native.bin').read_bytes():
                raise ValueError('Different restored voxel states')
        finally:
            os.chdir(parent)
    return snapshot, surface


def dimensions(label):
    box = deserialize_message((INPUT/label).read_bytes(), DetectionFrame).box
    return box.width, box.depth, box.height


def world():
    config = yaml.safe_load((ORIGINAL/'scene.yaml').read_bytes())
    hull = scene.container_inner_geometry(config)
    geometry = yaml.safe_load((INPUT/'geometry.yaml').read_bytes())
    if hull.geometry_hash != json.loads(geometry['descriptor_json'])['geometry_hash']:
        raise ValueError('ULD geometry mismatch')
    transform, = (t for t in config['static_transforms']
                  if t['parent'] == 'world' and t['child'] == 'container_link')
    rotation = Rotation.from_euler('xyz', transform['rotation_rpy'])
    return config, hull, Transform(tuple(transform['translation']), tuple(rotation.as_quat()))
