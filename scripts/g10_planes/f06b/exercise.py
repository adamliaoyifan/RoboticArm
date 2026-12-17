"""Use the original R1948 scene and measurements, with no ROS graph or reference outputs."""
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import resource
import sys
from time import monotonic_ns

from moveit_msgs.msg import PlanningScene
import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
import yaml

from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import PlanarPaddingPolicy
from luggage_description.scene_tf_config_utils import origin_in_world
from luggage_msgs.msg import DetectionFrame
from luggage_planning.deploy.manual_handoff import _snapshot
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import build_private_snapshot

FILES = ('source.json volume.json states.bin active.bin evidence_sources.bin '
         'surface.json surface.cdr confirmation.json scene.cdr frame.cdr').split()
ROOT = Path('/input')
OWNER = 'isolated-r1948-replay'


def dump(name, value):
    Path(name).write_text(json.dumps(value, indent=2, allow_nan=False))


def overlay(box, container):
    """Use measured pick geometry and a displaced test pose to expose swapped phases."""
    size = (box.width, box.depth, box.height)
    policy = PlanarPaddingPolicy(**yaml.safe_load((ROOT/'attachment.yaml').read_text()))
    geometry = freeze_geometry(size, (0., 0., box.height/2), (1., 0., 0., 0.), policy)
    p, q = box.pose.position, box.pose.orientation
    pick = Transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
    settled = container.compose(Transform((0., 0., 1.30 + box.height/2), (0., 0., 0., 1.)))
    return dict(pickup_object_id=box.id, geometry=geometry, world_from_pick_box=pick,
                world_from_settled_box=settled)


def phases(provider, current, box, container):
    args = overlay(box, container)
    first = provider.phases(current, owner_id=OWNER, **args)
    for phase in ('pick', 'carry', 'retreat'):
        Path(phase+'.cdr').write_bytes(first.for_phase(phase).scene_cdr)
    second = provider.phases(current, owner_id=OWNER, stage='revalidation', **args)
    assert first.digests == second.digests
    assert all(event['hit'] for event in provider.events[-3:])
    dump('revalidation.json', dict(digests=second.digests, geometry=args['geometry'].to_dict()))


def run(case, mode):
    files = {name: (ROOT/case/name).read_bytes() for name in FILES}
    current = _snapshot(files)
    baseline = deserialize_message(files['scene.cdr'], PlanningScene)
    box = deserialize_message(files['frame.cdr'], DetectionFrame).box
    model = json.loads((ROOT/'metadata.json').read_text())['model_sha256']
    xyz, rpy = origin_in_world(yaml.safe_load((ROOT/'scene.yaml').read_text()))
    container = Transform(tuple(xyz), tuple(Rotation.from_euler('xyz', rpy).as_quat()))
    report = dict(height=box.height, xyz=xyz, quaternion=container.quaternion_xyzw,
                  inputs={k: sha256(v).hexdigest() for k, v in files.items()})
    if mode in ('baseline', 'rollback'):
        start = monotonic_ns()
        try:
            snapshot = build_private_snapshot(
                current.surface, baseline, model, container, volume=current.volume,
                collision_margin_m=0., envelope_height_m=box.height if mode == 'baseline' else None,
                scene_report=report.setdefault('scene', {}))
        except ValueError as exc:
            if mode != 'rollback' or str(exc) != 'private obstacle budget exceeded':
                raise
            report['native_error'] = str(exc)
        else:
            assert mode == 'baseline' and report['scene']['boxes'] == 19619
            report['size'] = len(snapshot.scene_cdr)
        report['seconds'] = (monotonic_ns()-start)/1e9
    else:
        from luggage_planning.joint_operation.study_scene import StudySceneProvider
        start = monotonic_ns()
        provider = StudySceneProvider(current, owner_id=OWNER, envelope_height_m=box.height)
        try:
            snapshot = provider.build(current, baseline, model, container, owner_id=OWNER)
            report.update(seconds=(monotonic_ns()-start)/1e9, size=len(snapshot.scene_cdr),
                          scene=provider.events[-1])
            # A new but identical ROS message must be accepted independently of Python identity.
            refresh_scene = deserialize_message(files['scene.cdr'], PlanningScene)
            start = monotonic_ns()
            refreshed = provider.build(current, refresh_scene, model, container,
                                       owner_id=OWNER, stage='refresh')
            report['refresh_ms'] = (monotonic_ns()-start)/1e6
            assert snapshot == refreshed and provider.events[-1]['hit']
            assert report['scene']['boxes'] == 19619 and report['scene']['lost_cells'] == 0
            if mode == 'live':
                Path('initial.cdr').write_bytes(snapshot.scene_cdr)
                Path('refresh.cdr').write_bytes(refreshed.scene_cdr)
                env = provider.envelope
                np.savez_compressed('volume.npz', lower=env.lower, upper=env.upper,
                                    closed=env.closed, added=env.added)
                phases(provider, current, box, container)
                assert all(e['builds'] == 1 and e['rebuilds'] == 0 for e in provider.events)
                stamp = refresh_scene.robot_state.joint_state.header.stamp
                stamp.nanosec = (stamp.nanosec + 1) % 10**9
                start = monotonic_ns()
                changed = provider.build(current, refresh_scene, model, container,
                                         owner_id=OWNER, stage='joint_change')
                report['joint_change_s'] = (monotonic_ns()-start)/1e9
                assert changed.identity != snapshot.identity
                Path('joint_change.cdr').write_bytes(changed.scene_cdr)
                restored = provider.build(current, baseline, model, container,
                                          owner_id=OWNER, stage='joint_restore')
                assert restored.identity == snapshot.identity
                assert provider.events[-1]['rebuilds'] == 0
                different = replace(current, source=replace(current.source,
                                    map_revision=current.source.map_revision+1))
                try:
                    provider.build(different, baseline, model, container,
                                   owner_id=OWNER, stage='changed_revision')
                except ValueError as exc:
                    assert str(exc) == 'STUDY_MAP_CHANGED'
                else:
                    raise AssertionError('changed revision accepted')
        finally:
            dump('events.json', provider.events)
    report['rss_kib'] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    dump('scene.json', report)
    assert baseline == deserialize_message(files['scene.cdr'], PlanningScene)
    print(case, mode, report['seconds'], report.get('refresh_ms'), flush=True)


if __name__ == '__main__':
    run(*sys.argv[1:])
