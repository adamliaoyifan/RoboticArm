"""Replay the 46 pinned P1 Prepare admissions with the P3 owner projection.

Pass the frozen p1_capacity_10r_w0.20261222_074948_8895ffa2 directory.
Only the diagnostic draft is regenerated. No execution or certification.
"""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from moveit_msgs.msg import PlanningScene
import numpy as np
from rclpy.serialization import deserialize_message
import yaml

from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.input_geometry import observed_geometry, continuous_model
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_packing.placement_geometry import PlacementGeometry, rotation
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.joint_operation.admission_replay import prepare_replay, read_object
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.requests import _placement_surface
from luggage_planning.placement_prior.snapshot import build_private_snapshot
from luggage_sim_runtime.operation_launch import operation_owner
from frozen_policy import with_current_drop_policy
from test_voxel_parity import native


def compose(snapshot, config, projection):
    """Replay the owner write on copies of the archived pages and rejoin the surface."""
    volume = snapshot['volume']
    nx, ny, nz = config.dimensions_xyz
    assert volume['resolution'] == config.resolution_m
    assert [nx, ny, nz] == projection['dimensions_xyz']
    active = np.asarray(volume['active'], dtype=bool).reshape(nz, ny, nx)
    states = np.frombuffer(volume['states'], np.uint8).copy().reshape(active.shape)
    sources = np.frombuffer(volume['evidence_sources'], np.uint8).copy().reshape(active.shape)
    states[~active] = 3  # Restore native inactive state before assemble_snapshot.
    x, y, z = np.asarray(projection['cells']).T
    assert active[z, y, x].all()
    states[z, y, x] = 2
    sources[z, y, x] = 3
    known = ((states == 1) | (states == 2)).sum(0)
    counts = active.sum(0)
    highest = np.where((states == 2) & (sources == 1), np.arange(nz)[:, None, None], -1).max(0)
    metadata = snapshot['confirmation']
    columns = []
    for j, i in np.ndindex(ny, nx):
        k = int(highest[j, i])
        top = min(volume['floor_z']+volume['resolution']*(k+1), snapshot['confirmed_record']['ceiling_z_container'])
        m = metadata['measured_top_z_container'][i][j]
        columns.append(dict(x=i, y=j, active_count=int(counts[j, i]), known_count=int(known[j, i]),
                            has_occupied=k >= 0, top_z=top, measured_top_z=m,
                            has_measured_top=k >= 0 and m is not None and top-volume['resolution'] <= m < top))
    layer = metadata['elevation_stats_v1']
    identity = dict(layer['identity'], config_digest=config.config_digest)
    return assemble_snapshot(config, identity, layer['validity_generation'], columns, states.tobytes(),
        scene_revision=snapshot['map_source']['scene_revision'], request_id='offline-replay',
        evidence_sources=sources.tobytes(), cargo_geometry_json=tuple(volume['cargo_geometry_json']),
        elevation_stats_v1=dict(layer, identity=identity))


def decide(case, tmp, request, scene, data, snapshot, gate):
    """Rebuild the private MoveIt world, preserving every unrelated object."""
    private = build_private_snapshot(data.surface, deserialize_message((case/'scene.cdr').read_bytes(), PlanningScene),
        request['model_sha256'], Transform(**snapshot['world_from_container']), collision_margin_m=0., volume=data.volume)
    (tmp/'scene.cdr').write_bytes(private.scene_cdr)
    digest = hashlib.sha256(private.scene_cdr).hexdigest()
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    with CoreClient(prefix, tmp/'core', urdf=case.parent/'robot.urdf', srdf=case.parent/'robot.srdf') as client:
        response = client.call(dict(request, scene_cdr_path=str(tmp/'scene.cdr'),
            geometry=dict(scene, cargo_scene_sha256=digest), scene_sha256=digest,
            request_start_steady_s=time.monotonic(), draft_path=str(tmp/'draft.cdr'), motion_path=str(tmp/'motion.cdr')))
    assert response['status'] != 'INPUT_INVALID', response
    result = dict(status=response['status'], complete=response['complete'], decision_reason=response['reason'])
    if response['complete']:
        selected = response['selected']
        target = selected['placement']['container_from_box']
        gap = selected['chosen_vertical']['release_gap_m']
        box, = request['boxes']
        contact = next(c for c in box['contacts'] if c['observation_id'] == selected['contact_sha256'])
        tool, local = contact['box_from_tool'], contact['tool_from_collision_box']
        basis = rotation(tool['quaternion_xyzw'])
        view = PlacementGeometry(box['dimensions_wdh'], contact['collision_dimensions_wdh'],
            tool['translation']+basis@local['translation'], basis@rotation(local['quaternion_xyzw']),
            contact['observation_id'])
        assert gate(gap, view).pose_verdict(target['translation'], target['quaternion_xyzw'])['accepted']
        result.update(selected=target, selected_gap=gap, contact=contact['observation_id'])
    return result


def run(folder, tmp):
    branch = json.loads((folder/'branches.jsonl').read_text())
    record = read_object(folder, branch['replay_sha256'])
    snapshot = read_object(folder, record['snapshot_sha256'])
    original, target = prepare_replay(record, snapshot)
    before = original.pose_verdict(target.translation, target.quaternion_xyzw)
    assert record['expected']['accepted'] and before['accepted'], before
    case = folder.parents[1]/'cpp'/folder.name
    world = case.parents[3]
    profile = json.loads((world/'operation_profile.json').read_text())['resolved']
    share = Path(get_package_share_directory('luggage_description'))
    profile['scene_tf_config'] = str(share/'config'/Path(profile['scene_tf_config']).name)
    owner = operation_owner(profile, tmp, snapshot['confirmation']['lidar_floor_range_error_m'])
    config = ObserverConfiguration.load(owner.geometry_file, owner.observer_config_file)
    path = Path(owner.observer_config_file)
    projection = json.loads((path.parent/yaml.safe_load(path.read_bytes())['structure_file']).read_bytes())
    data = compose(snapshot, config, projection)
    settings = snapshot['support_params']
    volume = KnownFreeVolume(evidence_from_volume(data.volume))
    surface = _placement_surface(data.surface)[0]
    model = continuous_model(data.surface, data.volume, surface, volume,
                             settings['min_support_ratio'], settings['support_thresholds'])
    scene, _ = observed_geometry(load_scene_tf_config(profile['scene_tf_config']), data,
        (case/'scene.cdr').read_bytes(), support_policy=settings['support_policy'],
        min_support_ratio=settings['min_support_ratio'], support_thresholds=settings['support_thresholds'],
        support_model=model)
    request = json.loads((case/'input.json').read_text())
    selected = json.loads((case/'result.json').read_text())['selected']
    box, = request['boxes']
    contact = next(c for c in box['contacts'] if c['observation_id'] == selected['contact_sha256'])

    def gate(gap, geometry=original.geometry):
        return SelectedPoseAdmission(surface, original.size, volume_verifier=volume,
            params=record['inputs']['solver_params'], geometry=geometry, release_gap_m=gap, support_model=model)

    gap = record['inputs']['release_gap_m']
    after = gate(gap).pose_verdict(target.translation, target.quaternion_xyzw)
    row = dict(scene=scene, box=dict(box, contacts=[contact]),
               target=record['inputs']['settled_box_pose_container'], gap=gap)
    critical = world.parent.name == 'R10' and len(scene['placed']) == 4
    if critical:
        row['generate'] = request['vertical_policy']['release_gap_candidates_m']
    cpp = native([row])[0]
    result = dict(run=world.parent.name, box=len(scene['placed'])+1, pose=list(target.translation),
                  before=before['accepted'], after=after['accepted'], reason=after['reason'],
                  cpp=cpp['accepted'], nominal_lifted=cpp['nominal_lifted'])
    assert cpp['accepted'] == after['accepted'] == (not critical), result
    if critical:
        assert cpp['nominal_lifted'] and after['reason'] == 'release_envelope_volume_occupied'
        count = 0
        for alt in cpp['alternatives']:
            pose = alt['container_from_box']
            for gap in alt['admissible_gaps_m']:
                assert gate(gap).pose_verdict(pose['translation'], pose['quaternion_xyzw'])['accepted'], alt
                count += 1
        result.update(alternative_poses=len(cpp['alternatives']), accepted_gaps=count)
        if 'max_combined_release_drop_m' not in request['vertical_policy']:
            request = with_current_drop_policy(request)
        result.update(decide(case, tmp, request, scene, data, snapshot, gate))
    print(json.dumps(result), flush=True)
    return result


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        files = Path(sys.argv[1]).glob('R??/world/operation/prepare/admission/*/branches.jsonl')
        rows = [run(f.parent, Path(tmp)) for f in sorted(files)]
        assert len(rows) == 46 and sum(r['after'] for r in rows) == 45
