"""Non-contact coverage at the C++ process boundary."""
import json
import subprocess

import numpy as np
import pytest
from ament_index_python.packages import get_package_prefix
from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_description.payload_geometry.phase_geometry import PlacedGeometry, carried_geometry
from luggage_packing.placement_geometry import PlacementGeometry
from luggage_packing.placement_volume_query import KnownFreeVolume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission

from test_cpp_geometry_controls import BOX_DIRECTION, PATCH_DIRECTION, box, pose, scene


@pytest.fixture
def client():
    return get_package_prefix("luggage_decision_core") + "/lib/luggage_decision_core/decision_core_cli"


def placements(client, data, item=None):
    job = dict(operation="placements", scene=data, box=item or box(bearing_direction=dict(BOX_DIRECTION)))
    result = subprocess.run([client], input=json.dumps(job)+"\n", text=True,
                            capture_output=True, check=True, timeout=15)
    return json.loads(result.stdout.splitlines()[-1])


def stacked():
    data = scene()
    data.update(identity='a'*64, surface_pitch_m=.02, surface_origin_xy=[0., 0.],
                min_support_ratio=.6, cargo_scene_sha256='b'*64)
    data['hull']['upper'][:2] = [.4, .3]
    data['supports'] = [dict(lower=[0., 0., .73], upper=[.24, .3, .73],
                             z_container=.73, observed=True, authority=data['identity'],
                             measured_direction=dict(PATCH_DIRECTION))]
    data['placed'] = [dict(id='old', lower=[0., 0., .53], upper=[.4, .3, .72],
                           collision=dict(pose=pose(.2, .15, .625), dimensions=[.4, .3, .19],
                                          version=3, digest='c'*64))]
    data['clearance_columns'] = [dict(lower=[.24, 0., .73], upper=[.4, .3, .73],
                                      authority=data['identity'])]
    return data


def test_clearance_never_creates_contact_or_proposals(client):
    data = stacked()
    rows = placements(client, data)['placements']
    assert rows
    for row in rows:
        assert row['support_ratio'] == pytest.approx(.6)
        assert row['support_authority'] == data['identity'] + ';'
    data['supports'][0]['upper'][0] = .22
    data['clearance_columns'][0]['lower'][0] = .22
    assert not placements(client, data)['placements']
    data['supports'] = []
    assert not placements(client, data)['placements']


@pytest.mark.parametrize('case', ['missing', 'above', 'blocker', 'cargo', 'unproven'])
def test_contact_alone_does_not_authorize_a_hole(client, case):
    data = stacked()
    patch = data['clearance_columns'][0]
    if case == 'missing':
        patch['lower'][0] += .02
    elif case == 'above':
        patch['lower'][2] = patch['upper'][2] = .75
    elif case == 'blocker':
        data['blocked'] = [dict(lower=[.25, .1, .74], upper=[.26, .2, .75])]
    elif case == 'cargo':
        data['placed'][0]['collision']['dimensions'][2] = .24
    else:
        del data['clearance_columns']
    assert not placements(client, data).get('placements')


@pytest.mark.parametrize('case', ['identity', 'grid', 'model', 'scene', 'threshold', 'unrelated', 'level_zero'])
def test_invalid_clearance_authority_fails_closed(client, case):
    data = stacked()
    if case == 'identity':
        data['clearance_columns'][0]['authority'] = 'd'*64
    elif case == 'grid':
        data['clearance_columns'][0]['lower'][0] = .241
    elif case == 'model':
        data['placed'] = []
    elif case == 'unrelated':
        data['placed'][0]['collision']['pose'] = pose(1., 1., .625)
    elif case == 'level_zero':
        patch = data['clearance_columns'][0]
        patch['lower'][2] = patch['upper'][2] = data['hull']['lower'][2]
    elif case == 'threshold':
        data['min_support_ratio'] = .59
    else:
        del data['cargo_scene_sha256']
    assert placements(client, data)['status'] == 'INPUT_INVALID'


def test_retained_overlap_leaves_a_legal_floor_alternative(client):
    data = stacked()
    data['hull']['upper'][0] = .9
    data['supports'].append(dict(lower=[.5, 0., .53], upper=[.9, .3, .53],
                                 z_container=.53, observed=True, authority=data['identity']))
    old = data['placed'][0]
    old['upper'][2] = .74
    old['collision'].update(pose=pose(.2, .15, .635), dimensions=[.4, .3, .21])
    rows = placements(client, data)['placements']
    assert rows and all(row['lower'][2] == .53 for row in rows)


@pytest.mark.parametrize('top_z, level, full, reason', [
    (1.03, 25, False, None),                     # equality at the first free face
    (1.03, 26, False, 'unknown_above_floor'),    # clean contact, one voxel too high
    (1.04, 25, False, 'volume_occupied'),        # valid clearance, 10 mm penetration
    (1.04, 26, False, 'unknown_above_floor'),    # archived combination
    (1.03, 0, False, 'unknown_above_floor'),
    (1.03, 25, True, None),
    (1.04, 25, True, 'volume_occupied'),
    (1.0305, 25, False, None),
    (1.03 + PENETRATION_TOLERANCE_M, 25, False, None),
    (1.0315, 25, False, 'volume_occupied'),
])
def test_retained_solid_and_clearance_are_independent(client, top_z, level, full, reason):
    # The same 20 x 15 footprint in two frames. Packing centres the grid
    # at (0, 0), while the CLI fixture starts its grid at (0, 0).
    data = stacked()
    old = data['placed'][0]
    old.update(lower=[0., 0., top_z-.25], upper=[.4, .3, top_z])
    dims = (.4, .3, .25)
    old['collision'].update(pose=pose(.2, .15, top_z-.125), dimensions=dims)
    top = data['supports'][0]
    top['lower'][2] = top['upper'][2] = top['z_container'] = 1.03
    if full:
        top['upper'][0] = .4
    if full or not level:
        del data['clearance_columns']
    else:
        column = data['clearance_columns'][0]
        column['lower'][2] = column['upper'][2] = .53 + level*.02

    attachment = freeze_geometry(dims, (0., 0., -.125), (0., 0., 0., 1.),
                                 EnvelopeLimits(0., (0., 0., 0.), (0., 0.), 0.))
    cargo = carried_geometry(attachment, object_id='old', measurement_id='sensor')
    retained = cargo.retain_after_release('release_pending').retain_after_release('placed_retained')
    model = PlacedGeometry(retained, 'container_link', (0., 0., top_z-.125), (0., 0., 0., 1.))
    grid = dict(resolution=.02, nx=20, ny=15, observer_source=dict(map_revision=3))
    size = (.4, .3, 1.)
    contact = np.ones((20, 15), dtype=bool)
    if not full:
        contact[12:, :] = False
    surface = dict(grid, inner_size=size, height=np.where(contact, .5, 0.),
                   confidence=np.where(contact, 'sensor', 'geometry'),
                   state=np.where(contact, 'occupied', 'free'),
                   geometry_descriptor=cuboid_from_inner_size(size, floor_z=.53).descriptor())
    states = np.ones((50, 15, 20), dtype=np.uint8)
    sources = states.copy()
    if level and not full:
        # Even the too-high projection is attributable by closed face contact.
        states[level-1, :, 12:] = 2
        sources[level-1, :, 12:] = 5
    volume = KnownFreeVolume(dict(grid, nz=50, floor_z=.53, origin_xy=(-.2, -.15),
        states=states.tobytes(), evidence_sources=sources.tobytes(), active=np.ones_like(states),
        cargo_geometry_json=(json.dumps(model.record()),)))
    gate = SelectedPoseAdmission(surface, dims, volume_verifier=volume,
                                 params=dict(hull_margin=0.))
    verdict = gate.pose_verdict((0., 0., 1.155), (0., 0., 0., 1.))
    assert verdict['support_ratio'] == pytest.approx(1. if full else .6)
    assert verdict['reason'] == reason
    item = box(dimensions=dims, bearing_direction=dict(BOX_DIRECTION))
    rows = placements(client, data, item)['placements']
    assert bool(rows) == verdict['accepted']
    for row in rows:
        assert row['stack_alternated'] and row['directed_yaw_deg'] == 0
        assert row['support_ratio'] == pytest.approx(verdict['support_ratio'])


@pytest.mark.parametrize('unknown_at_release', [False, True])
def test_r08_boundary_cell_uses_nominal_support_and_conservative_release(client, unknown_at_release):
    # R08/4 nominal xmax falls 6 nm short of column [44,47]. Its release
    # envelope enters that column. Isolate it from the illegal L2 overlap.
    center = np.array([-.14000001189755623, -.025000002980232305, 1.155])
    dims = (.550000011920929, .4000000059604645, .25)
    conservative = (dims[0]+.02, dims[1]+.02, dims[2])
    origin = (-.745, -.985)
    cell = np.array([*origin, .53]) + .02*np.array([44, 47, 27])
    assert center[0]+dims[0]/2 < cell[0] < center[0]+conservative[0]/2
    size = (1.49, 1.97, 1.)
    grid = dict(nx=75, ny=99, resolution=.02)
    state = np.full((75, 99), 'occupied')
    state[44, 47] = 'unknown'
    surface = dict(grid, inner_size=size, origin_local=origin, state=state,
                   height=np.full(state.shape, .5),
                   geometry_descriptor=cuboid_from_inner_size(size, floor_z=.53).descriptor())
    states = np.ones((50, 99, 75), dtype=np.uint8)
    data = scene()
    data['hull'] = dict(lower=[*origin, .53], upper=[.745, .985, 1.53])
    lo, hi = center[:2]-np.array(dims[:2])/2, center[:2]+np.array(dims[:2])/2
    data['supports'] = [dict(lower=[*lo, 1.03], upper=[*hi, 1.03], z_container=1.03,
                             observed=True, authority=data['identity'],
                             measured_direction=dict(PATCH_DIRECTION))]
    if unknown_at_release:
        states[27, 47, 44] = 0
        data['blocked'] = [dict(lower=cell.tolist(), upper=(cell+.02).tolist())]
    volume = KnownFreeVolume(dict(grid, nz=50, origin_xy=origin, floor_z=.53, states=states.tobytes()))
    geometry = PlacementGeometry(dims, conservative, (0., 0., 0.), np.eye(3), 'fixture')
    gate = SelectedPoseAdmission(surface, dims, volume_verifier=volume,
                                 geometry=geometry, release_gap_m=.05)
    verdict = gate.pose_verdict(center, (0., 0., 0., 1.))
    assert verdict['unknown_columns'] == 0
    assert verdict['reason'] == ('release_envelope_volume_unknown' if unknown_at_release else None)
    item = box(dimensions=dims, bearing_direction=dict(BOX_DIRECTION))
    for contact in item['contacts']:
        offset = np.array(contact['box_from_tool']['translation'])
        contact.update(collision_dimensions_wdh=conservative, tool_from_collision_box=pose(*-offset))
    rows = placements(client, data, item)['placements']
    assert bool(rows) == verdict['accepted']
    for row in rows:
        assert row['container_from_box']['translation'] == pytest.approx(center, abs=1e-12)
