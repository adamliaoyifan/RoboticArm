"""Run identical poses, frozen contacts and native cells through both Prepare gates."""
import itertools
import json
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_packing.placement_geometry import PlacementGeometry
from luggage_packing.placement_volume_query import KnownFreeVolume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission


def native(rows):
    binary = Path(get_package_prefix('luggage_decision_core'))/'lib/luggage_decision_core/decision_voxel_controls'
    return json.loads(subprocess.check_output([str(binary), '--replay'], input=json.dumps(rows).encode()))


def pose(xyz, rotation=Rotation.identity()):
    return dict(translation=list(xyz), quaternion_xyzw=rotation.as_quat().tolist())


def test_voxel_admission_matrix():
    pitch, floor, n = .02, .53, 20
    origin = np.array([-.2, -.2, floor])
    surface = dict(resolution=pitch, nx=n, ny=n, inner_size=[.4]*3, floor_z=0.,
                   center_base=[0., 0., floor+.2], yaw=0., state=[['free']*n]*n,
                   height=[[0.]*n]*n, confidence=[['sensor']*n]*n,
                   geometry_descriptor=cuboid_from_inner_size([.4]*3, floor_z=floor).descriptor())
    base = dict(identity='test', frame='container_absolute', world_from_container=pose([0.]*3),
                surface_pitch_m=pitch, surface_origin_xy=origin[:2].tolist(),
                hull=dict(lower=origin.tolist(), upper=(origin+.4).tolist()), hull_planes=[], placed=[],
                supports=[dict(lower=origin.tolist(), upper=[.2,.2,floor], z_container=floor,
                               observed=True, authority='test')])
    size = [.08, .06, .08]
    tool = np.array([.01, 0., .04])
    rows, expected = [], []
    # At each stage test touching, sub-mm, equality and deeper penetration.
    # Rotated contacts include a true corner miss inside the projected AABB.
    depths = [0., 1e-8, PENETRATION_TOLERANCE_M/2, PENETRATION_TOLERANCE_M,
              PENETRATION_TOLERANCE_M+1e-8, .005]
    for yaw, gap, source, phase, depth in itertools.product(
            range(0, 360, 90), [.01, .015, .05], [0, 1, 3],
            ['nominal', 'lifted', 'release', 'yaw', 'tilt', 'corner'], depths):
        body = Rotation.from_euler('z', yaw, degrees=True)
        local = Rotation.from_euler('xyz', dict(yaw=[0,0,37], tilt=[6,4,27],
                                               corner=[0,0,45]).get(phase, [0,0,0]), degrees=True)
        dims = [.14, .12, .09] if phase not in ('nominal', 'lifted') else size
        offset = np.array([.006, -.003, .012]) if dims != size else np.zeros(3)
        geometry = PlacementGeometry(size, dims, offset, local.as_matrix(), 'test')
        axes = (body*local).as_matrix()
        vertex = axes @ (np.sign(axes[0])*np.array(dims)/2)
        # Rightmost point centered on the Y span of the cell, or at the
        # unoccupied AABB corner. Lifted-only cell starts at the settled top.
        y = (np.abs(axes[1]) @ dims)/2 - .005 if phase == 'corner' else vertex[1]
        center = np.array([.08-vertex[0]+depth, .01-y, floor+.04]) - body.apply(offset*[1,1,0])
        key = np.array([14, 10, dict(nominal=0, lifted=4).get(phase, 3)])
        low = origin + key*pitch
        state = 2 if source else 0
        scene = dict(base, blocked=[dict(lower=low.tolist(), upper=(low+pitch).tolist(), state=state)])
        target = pose(center, body)
        contact = dict(observation_id='test', offset_box_m=tool.tolist(),
                       box_from_tool=pose(tool), collision_dimensions_wdh=dims,
                       tool_from_collision_box=pose(offset-tool, local))
        box = dict(id='box', dimensions_wdh=size, world_from_pick_box=pose([0.]*3), contacts=[contact])
        rows.append(dict(scene=scene, box=box, target=target, gap=gap))
        states = np.ones((n,n,n), np.uint8)
        sources = states.copy()
        states[tuple(key[::-1])] = state
        sources[tuple(key[::-1])] = source
        volume = KnownFreeVolume(dict(resolution=pitch, nx=n, ny=n, nz=n, origin_xy=origin[:2],
            floor_z=floor, states=states.tobytes(), evidence_sources=sources.tobytes()))
        gate = SelectedPoseAdmission(surface, size, volume_verifier=volume, geometry=geometry,
                                     release_gap_m=gap)
        verdict = gate.pose_verdict(center, target['quaternion_xyzw'])
        accepted = verdict['accepted']
        if phase in ('nominal', 'lifted', 'release', 'corner'):
            assert accepted == (phase == 'corner' or depth <= (PENETRATION_TOLERANCE_M if source else 1e-12)), (
                yaw, gap, source, phase, depth, verdict)
        expected.append(accepted)
    assert [row['accepted'] for row in native(rows)] == expected
