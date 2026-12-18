"""A partial O column can support floor contact without clearing its unknown cells."""
from pathlib import Path

import numpy as np
import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message

from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.input_geometry import observed_geometry
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_mapping.configuration import owner_configuration
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry

from test_cpp_geometry_controls import box


def floor_snapshot(tmp_path, *, clearance, source=1, enabled=True):
    scene = Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    observer = Path(get_package_share_directory('uld_occ_observer'))/'config/observer.yaml'
    owner = owner_configuration(backend='observer', scene=str(scene), resolution_override=.02,
        observer_config=observer, artifact_root=tmp_path, lidar_ray_policy='bounded_surface',
        lidar_floor_range_error_m=.005 if enabled else None)
    config = ObserverConfiguration.load(owner.geometry_file, owner.observer_config_file)
    hull = config.descriptor()
    identity = dict(epoch=1, map_revision=3, observed_revision=2, last_integrated_stamp_ns=10,
        geometry_hash=hull['geometry_hash'], config_digest=config.config_digest, clock_domain='ros',
        initialization_id='', declared_by='', initialization_stamp_ns=0)
    nx, ny, nz = config.dimensions_xyz
    z, y, x = np.ogrid[:nz, :ny, :nx]
    # A measured rectangular patch surrounded by unknown volume.
    # Clearance above contact includes room for the padded release envelope.
    edge = (z == 0).astype(int)
    free = ((z < clearance) & (x >= 17+edge) & (x < 57-edge)
            & (y >= 24+edge) & (y < 71-edge))
    columns = [dict(x=i, y=j, active_count=nz, known_count=int(free[:, j, i].sum()),
                    has_occupied=False, top_z=0.) for i in range(nx) for j in range(ny)]
    sources = free.astype(np.uint8)
    sources[0, free[0]] = source
    snapshot = assemble_snapshot(config, identity, 4, columns, free.tobytes(),
        evidence_sources=sources.tobytes(), scene_revision='scene', request_id='floor')
    geometry, _ = observed_geometry(load_scene_tf_config(str(scene)), snapshot,
                                    serialize_message(PlanningScene()))
    return snapshot, geometry


def test_floor_contact_and_volume_admission(tmp_path):
    snapshot, geometry = floor_snapshot(tmp_path, clearance=21)
    assert snapshot.surface.record()['state'][35][40] == 'unknown'
    patch, = geometry['supports']
    assert patch['floor_only'] and patch['z_container'] == .53
    assert patch['authority'] == snapshot.source.content_sha256
    item = box(dimensions=(.515, .393, .246))
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    with CoreClient(prefix, tmp_path/'core') as core:
        result = core.call(dict(operation='placements', scene=geometry, box=item))
        assert result['placements'], result
        assert all(p['lower'][2] == pytest.approx(.53) for p in result['placements'])
        _, low = floor_snapshot(tmp_path, clearance=8)
        assert low['supports'] and low['blocked']
        refused = core.call(dict(operation='placements', scene=low, box=item))
        assert not refused['placements'], refused

    def transform(p):
        return Transform(tuple(p['translation']), tuple(p['quaternion_xyzw']))

    placement = result['placements'][0]
    inverse = transform(placement['bindings'][0]['box_from_tool']).inverse()
    payload = freeze_geometry(item['dimensions_wdh'], inverse.translation,
                              inverse.quaternion_xyzw, load_attachment_geometry_policy())
    admission = BoundPlacementAdmission(snapshot.surface, snapshot.volume,
        transform(geometry['world_from_container']), release_gap_m=.05)
    verdict = admission.check(payload, transform(placement['container_from_box']))
    assert verdict['accepted'], verdict.get('reason')


def test_floor_requires_explicit_policy_and_sensor_free_bottom(tmp_path):
    measured, _ = floor_snapshot(tmp_path, clearance=21)
    declared, geometry = floor_snapshot(tmp_path, clearance=21, source=2)
    assert not geometry['supports']
    assert declared.source.content_sha256 != measured.source.content_sha256
    _, original = floor_snapshot(tmp_path, clearance=21, enabled=False)
    assert not original['supports']


@pytest.mark.parametrize('state', ['unknown', 'free'])
def test_floor_clips_chamfer_and_last_partial_voxel(state):
    from types import SimpleNamespace
    from luggage_decision_tools.input_geometry import floor_contacts
    from luggage_description.container_geometry import descriptor_from_scene_config
    scene = Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    hull = descriptor_from_scene_config(load_scene_tf_config(str(scene)))
    nx, ny = 75, 99
    volume = SimpleNamespace(dimensions_xyz=(nx, ny, 2), resolution_m=.02,
        origin_container=(-hull.half_x, -hull.half_y, hull.floor_z),
        source=SimpleNamespace(content_sha256='a'*64), active=[True]*(nx*ny),
        states=bytes([1])*(nx*ny), evidence_sources=bytes([1])*(nx*ny))
    surface = dict(state=[[state]*ny]*nx, confidence=[['sensor']*ny]*nx,
                   resolution_m=.02, origin_xy_container=volume.origin_container[:2],
                   floor_z_container=hull.floor_z, geometry_hash=hull.geometry_hash)
    patch, = floor_contacts(surface, volume, hull)
    assert patch['lower'] == [-hull.half_x, -hull.half_y, hull.floor_z]
    assert patch['upper'] == [hull.half_x, hull.chamfer.floor_y, hull.floor_z]
    assert patch.get('floor_only', False) == (state == 'unknown')
    surface['floor_z_container'] += .02
    with pytest.raises(ValueError, match='GRID_MISMATCH'):
        list(floor_contacts(surface, volume, hull))


def test_incomplete_floor_column_cannot_fill_a_gap_under_a_stack(tmp_path):
    from test_cpp_geometry_controls import scene, BOX_DIRECTION, PATCH_DIRECTION
    geometry = scene()
    geometry['min_support_ratio'] = .6
    # 72.5% of a .4 x .3 footprint supported. The remaining strip needs
    # independent evidence of clearance for an elevated placement.
    geometry['supports'] = [
        dict(lower=[0., 0., .75], upper=[.29, .3, .75], z_container=.75, measured_direction=PATCH_DIRECTION,
             observed=True, authority=geometry['identity']),
        dict(lower=[.29, 0., .53], upper=[.4, .3, .53], z_container=.53,
             observed=True, authority=geometry['identity'], floor_only=True)]
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    with CoreClient(prefix, tmp_path/'core') as core:
        request = dict(operation='placements', scene=geometry, box=box(bearing_direction=BOX_DIRECTION))
        assert not core.call(request)['placements']
        del geometry['supports'][1]['floor_only']
        assert core.call(request)['placements']


def test_support_threshold_is_explicit_in_native_input(tmp_path):
    snapshot, before = floor_snapshot(tmp_path, clearance=21)
    scene = Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    after, _ = observed_geometry(load_scene_tf_config(str(scene)), snapshot,
                                 serialize_message(PlanningScene()), min_support_ratio=.8)
    assert before['min_support_ratio'] == .6
    assert after == dict(before, min_support_ratio=.8)
