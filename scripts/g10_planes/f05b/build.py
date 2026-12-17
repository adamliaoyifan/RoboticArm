"""Offline scene generation. Only consume the sensor archive and calibration."""
import hashlib
import json
from pathlib import Path
import sys
from time import monotonic

from luggage_description.scene_tf_config_utils import origin_in_world
from luggage_msgs.msg import DetectionFrame
from luggage_planning.deploy.manual_handoff import _snapshot
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import build_private_snapshot
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
import yaml

out = Path(sys.argv[1])
archive = Path.home()/'RoboticArm-origin-master/docs/status/evidence/orin-g10-2012'
config = Path.home()/'robotarm_bags/g10-prescan-20261215-1759'
xyz, rpy = origin_in_world(yaml.safe_load((config/'scene.yaml').read_text()))
world = Transform(tuple(xyz), tuple(Rotation.from_euler('xyz', rpy).as_quat()))
model = json.loads((config/'metadata.json').read_text())['model_sha256']
inputs = ('source.json volume.json states.bin active.bin evidence_sources.bin '
          'surface.json surface.cdr confirmation.json scene.cdr frame.cdr').split()
for case, name in zip('AB', ('4a25856c93', '0dc66dcceb')):
    files = {k: (archive/name/k).read_bytes() for k in inputs}
    snap = _snapshot(files)
    scene = deserialize_message(files['scene.cdr'], PlanningScene)
    height = deserialize_message(files['frame.cdr'], DetectionFrame).box.height
    args = (snap.surface, scene, model, world)
    report = dict(height=height, xyz=xyz, quaternion=world.quaternion_xyzw,
                  inputs={k: hashlib.sha256(v).hexdigest() for k, v in files.items()})
    start = monotonic()
    try:
        build_private_snapshot(*args, volume=snap.volume, collision_margin_m=0.)
    except ValueError as error:
        assert str(error) == 'private obstacle budget exceeded'
        report.update(native_error=str(error), native_s=monotonic()-start)
    else:
        raise AssertionError('expected native rejection')
    if sys.argv[2] != 'rollback':
        start = monotonic()
        result = build_private_snapshot(*args, volume=snap.volume, collision_margin_m=0.,
                                        envelope_height_m=height, scene_report=report.setdefault('scene', {}))
        report.update(seconds=monotonic()-start, size=len(result.scene_cdr))
        (out/f'{case}.cdr').write_bytes(result.scene_cdr)
    (out/f'{case}.json').write_text(json.dumps(report, indent=2))
    print(case, report, flush=True)
    assert all((archive/name/k).read_bytes() == v for k, v in files.items())
    assert scene == deserialize_message(files['scene.cdr'], PlanningScene)
