import math

import pytest

from chain_planes import components, support
from simulation_verdict import mode_of, REQUIRED


def test_height_components_do_not_bridge_holes_or_steps():
    def segments(rows):
        return sorted(((len(points), z) for z, points in components(rows)), reverse=True)

    assert segments([(0,0,.8),(0,1,.8),(0,3,.8),(0,2,.9)]) == [(2,.8),(1,.9),(1,.8)]
    with pytest.raises(ValueError):
        segments([(0,0,.8),(0,0,.9)])


def test_clip_support_to_footprint_and_reject_wrong_authority_or_coverage():
    patch = dict(lower=[0,0,.5], upper=[1,2,.5], observed=True, authority='occ', z_container=.5)
    scene = dict(identity='occ', supports=[patch, patch], placed=[], blocked=[], min_support_ratio=.6)
    target = dict(lower=[0,0,.5], upper=[1.5,1,.7], support_authority='occ;occ;', support_ratio=2/3)
    assert support(scene, target, 'occ')['contact_area_m2'] == 1
    for invalid in [dict(support_ratio=1.), dict(support_authority='forged;'),
                    dict(support_authority='occ;'), dict(support_ratio=float('nan')),
                    dict(layer_id=0)]:
        with pytest.raises(ValueError):
            support(scene, dict(target, **invalid), 'occ')
    with pytest.raises(ValueError):
        support(scene, target, 'other')


@pytest.fixture
def continuous():
    source, digest = 'a'*64, 'b'*64
    limits = dict(max_predicted_settlement_m=.03, contact_upper_epsilon_m=.001,
                  coplanarity_band_m=.01, max_plane_rms_m=.003, max_plane_tilt_rad=math.pi/180)
    direction = dict(kind='body_slope', yaw_rad=math.pi, uncertainty_rad=.02, confidence=.9)

    def face(x0, x1, native, physical):
        return dict(lower=[x0, 0., native], upper=[x1, 1., native], z_container=native,
                    observed=True, authority=source, source=1, owner_id='old', support_valid=True,
                    layer_id=1, physical_z_container=physical, plane_rms_m=.001, tilt_rad=.005,
                    mean_var_z_m2=1e-7, settlement_m=native-physical, max_settlement_m=.03,
                    elevation_evidence_digest=digest, measured_direction=direction.copy())

    pose = dict(translation=[.55, .5, .645], quaternion_xyzw=[0., 0., 0., 1.])
    old = dict(id='old', lower=[0., 0., .5], upper=[1.1, 1., .79],
               collision=dict(pose=pose, dimensions=[1.1, 1., .29], version=3, digest='c'*64))
    column = dict(lower=[.7, 0., .8], upper=[1.1, 1., .8], authority=source)
    scene = dict(identity=source, frame='container_absolute', surface_pitch_m=.1,
                 surface_origin_xy=[0., 0.], hull=dict(lower=[0., 0., .5], upper=[2., 2., 2.]),
                 support_policy='continuous_plane_contact_v2', support_thresholds=limits,
                 elevation_evidence_digest=digest, min_support_ratio=.6, placed=[old], blocked=[],
                 supports=[face(0., .3, .79, .785), face(.3, .7, .8, .784)],
                 clearance_columns=[column], cargo_scene_sha256='d'*64)
    target = dict(lower=[.1, .1, .8], upper=[1.1, .9, 1.], box_id='new', directed_yaw_deg=0,
                  container_from_box=dict(translation=[.6, .5, .9], quaternion_xyzw=[0., 0., 0., 1.]),
                  layer_id=1, support_ratio=.6, support_authority=source+';', stack_alternated=True,
                  support_policy=scene['support_policy'], elevation_evidence_digest=digest,
                  predicted_settlement_interval_m=[.015, .016])
    box = dict(id='new', dimensions_wdh=[1., .8, .2],
               bearing_direction=dict(kind='body_slope', yaw_rad=0., uncertainty_rad=.01, confidence=0.))
    return scene, target, source, box


def test_physical_layer_clips_faces_and_uses_the_collision_bottom(continuous):
    result = support(*continuous)
    assert result['contact_area_m2'] == pytest.approx(.48)
    assert result['footprint_m2'] == pytest.approx(.8)
    assert result['support_patches'] == 2 and result['layer_id'] == 1
    assert result['predicted_settlement_interval_m'] == pytest.approx([.015, .016])


def test_model_clearance_is_known_but_never_bearing(continuous):
    scene, target, source, _ = continuous
    second = scene['supports'][1]
    second.update(lower=[.3, 0., .79], upper=[.7, 1., .79], z_container=.79, settlement_m=.006)
    assert support(*continuous)['contact_area_m2'] == pytest.approx(.48)
    del scene['clearance_columns']
    scene['supports'].append(dict(lower=[.7, 0., .8], upper=[1.1, 1., .8], z_container=.8,
                                  authority=source, observed=True, support_valid=False))
    assert support(*continuous)['contact_area_m2'] == pytest.approx(.48)
    target['support_ratio'] = 1.
    with pytest.raises(ValueError, match='coverage'):
        support(*continuous)


def test_consistent_layer_relabeling_cannot_replace_fitted_heights(continuous):
    scene, target, _, _ = continuous
    for face in scene['supports']:
        face['layer_id'] = 2
    target['layer_id'] = 2
    with pytest.raises(ValueError):
        support(*continuous)


def test_one_owner_cannot_supply_conflicting_directions(continuous):
    scene, _, _, _ = continuous
    scene['supports'][0]['measured_direction']['yaw_rad'] = 0.
    with pytest.raises(ValueError):
        support(*continuous)


def test_continuous_floor_accepts_floor_only_but_not_physical_contact(continuous):
    scene, target, source, box = continuous
    del box['bearing_direction']
    patch = dict(lower=[0., 0., .5], upper=[1., 1., .5], z_container=.5,
                 observed=True, authority=source, floor_only=True)
    scene.update(supports=[patch], placed=[])
    del scene['clearance_columns'], scene['cargo_scene_sha256']
    target.update(layer_id=0, lower=[.1, .1, .5], upper=[1.1, .9, .7], support_ratio=.9,
                  predicted_settlement_interval_m=[0., 0.])
    target['container_from_box']['translation'][2] = .6
    del target['stack_alternated']
    assert support(*continuous)['contact_area_m2'] == pytest.approx(.72)
    patch['support_valid'] = True
    with pytest.raises(ValueError):
        support(*continuous)


def test_stack_uses_box_yaw_and_combined_uncertainty_across_wrap(continuous):
    _, target, _, box = continuous
    target['directed_yaw_deg'] = 270
    target['container_from_box']['quaternion_xyzw'] = [0., 0., -math.sqrt(.5), math.sqrt(.5)]
    box['dimensions_wdh'] = [.8, 1., .2]
    carried = box['bearing_direction']
    carried.update(kind='wheel_ends', yaw_rad=math.pi/2+.03)
    assert support(*continuous)['support_patches'] == 2
    carried['yaw_rad'] += 1e-8
    with pytest.raises(ValueError, match='stack direction'):
        support(*continuous)


@pytest.mark.parametrize('changes', [
    dict(yaw_rad=math.pi), dict(yaw_rad=-math.pi), dict(yaw_rad=True), dict(yaw_rad=math.nan),
    dict(uncertainty_rad=math.pi/2-.02), dict(uncertainty_rad=-.01),
    dict(confidence=1.01), dict(confidence=False), dict(kind='unknown')])
def test_stack_requires_valid_opposing_direction(continuous, changes):
    continuous[3]['bearing_direction'].update(changes)
    with pytest.raises(ValueError):
        support(*continuous)


def test_stack_requires_the_selected_box_and_bearing(continuous):
    scene, target, source, box = continuous
    for wrong in (None, dict(box, id='other'), dict(box, dimensions_wdh=[.8, 1., .2]),
                  dict(box, bearing_direction=None), dict(id='new', dimensions_wdh=box['dimensions_wdh'])):
        with pytest.raises(ValueError):
            support(scene, target, source, wrong)


def test_stack_must_alternate_with_every_contacting_owner(continuous):
    scene, _, _, _ = continuous
    first, second = scene['supports']
    first['owner_id'] = 'left'
    owner, = scene['placed']
    owner['lower'][0] = .3
    owner['collision']['pose']['translation'][0] = .7
    owner['collision']['dimensions'][0] = .8
    left = dict(id='left', lower=[0., 0., .5], upper=[.3, 1., .79],
                collision=dict(pose=dict(translation=[.15, .5, .645], quaternion_xyzw=[0., 0., 0., 1.]),
                               dimensions=[.3, 1., .29], version=3, digest='e'*64))
    scene['placed'].append(left)
    assert support(*continuous)['support_patches'] == 2
    second['measured_direction']['yaw_rad'] = 0.
    with pytest.raises(ValueError, match='stack direction mismatch'):
        support(*continuous)


def test_decision_binds_the_selected_input_box(continuous, tmp_path, monkeypatch):
    import chain_planes
    import chain_timing

    scene, placement, source, box = continuous
    operation = dict(request_id='req', box_id='new', observation_id='obs', observation_stamp_ns=1,
                     generation=3, map_revision=7)
    identity = dict(operation=operation, source=dict(content_sha256=source, map_revision=7),
                    support=dict(bearing_direction=box['bearing_direction'].copy()))
    inputs = dict(request_id='req', observation_identity='obs', geometry=scene, boxes=[dict(id='other'), box])
    selected = dict(placement=placement, chosen_vertical=dict(release_gap_m=.01),
                    world_from_pick_tool={}, world_from_release_tool={})
    records = {'identity.json': identity, 'input.json': inputs,
               'result.json': dict(complete=True, selected=selected, attempts=[])}
    monkeypatch.setattr(chain_timing, 'read', lambda path: records[path.name])
    monkeypatch.setattr(chain_planes, 'snapshot', lambda *args: {})
    cycle = dict(request_id='req', plan_digest='plan')
    frame = dict(exposure_ns=1, domain='obs', arrival=dict(model_name='new', generation=3))
    audit = dict(request='req', revision=7, plan='plan', certificate='cert', legs=list(range(6)),
                 certified_samples=1, top_ratio=.8)

    def replay():
        return chain_timing.decision(tmp_path, cycle, frame, audit)

    assert replay()['planes']['support_patches'] == 2
    for boxes in ([], [dict(box, id='other')], [box, box.copy()]):
        inputs['boxes'] = boxes
        with pytest.raises(ValueError, match='selected box'):
            replay()
    inputs['boxes'] = [box]
    for record, key in [(operation, 'box_id'), (inputs, 'request_id'), (inputs, 'observation_identity')]:
        previous = record[key]
        record[key] = 'foreign'
        with pytest.raises(ValueError, match='selected box binding'):
            replay()
        record[key] = previous
    identity['support']['bearing_direction']['confidence'] = False
    with pytest.raises(ValueError, match='selected box binding'):
        replay()
    identity['support']['bearing_direction']['confidence'] = 0.
    box['bearing_direction']['yaw_rad'] = .01
    with pytest.raises(ValueError, match='selected box binding'):
        replay()
    box['bearing_direction']['yaw_rad'] = identity['support']['bearing_direction']['yaw_rad'] = math.pi
    with pytest.raises(ValueError, match='stack direction mismatch'):
        replay()


@pytest.mark.parametrize('record,changes', [
    ('scene', dict(identity='other')), ('scene', dict(support_policy='unknown')),
    ('scene', dict(frame='world')), ('scene', dict(min_support_ratio=.61)),
    ('scene', dict(elevation_evidence_digest='0'*64)), ('scene', dict(support_thresholds={})),
    ('target', dict(support_authority=('a'*64+';')*2)), ('target', dict(support_ratio=.61)),
    ('target', dict(support_ratio=float('nan'))), ('target', dict(layer_id=True)),
    ('target', dict(layer_id=2)), ('target', dict(stack_alternated=False)),
    ('target', dict(support_policy='native_horizontal_contact_v1')),
    ('target', dict(predicted_settlement_interval_m=[.005, .016])),
    ('target', dict(predicted_settlement_interval_m=[.015, float('nan')])),
    ('target', dict(upper=[1.1, .9, .8])), ('target', dict(elevation_evidence_digest='0'*64)),
    ('patch', dict(observed=1)), ('patch', dict(predicted=False)), ('patch', dict(source=5)),
    ('patch', dict(authority='other')), ('patch', dict(elevation_evidence_digest='e'*64)),
    ('patch', dict(owner_id='unknown')), ('patch', dict(support_valid=False)),
    ('patch', dict(layer_id=2)), ('patch', dict(tilt_rad=.02)), ('patch', dict(plane_rms_m=.004)),
    ('patch', dict(mean_var_z_m2=-1.)), ('patch', dict(max_settlement_m=.031)),
    ('patch', dict(settlement_m=.015)), ('patch', dict(physical_z_container=.769, settlement_m=.021)),
    ('patch', dict(z_container=.8)), ('patch', dict(measured_direction=None)),
    ('patch', dict(floor_only=True)), ('patch', dict(non_bearing=True)),
    ('column', dict(authority='other')), ('column', dict(lower=[.6, 0., .8])),
    ('column', dict(lower=[.8, 0., .8])), ('column', dict(lower=[.7, 0., .9], upper=[1.1, 1., .9])),
])
def test_continuous_rejects_altered_evidence(continuous, record, changes):
    scene, target, _, _ = continuous
    records = dict(scene=scene, target=target, patch=scene['supports'][0],
                   column=scene['clearance_columns'][0])
    records[record].update(changes)
    with pytest.raises(ValueError):
        support(*continuous)


@pytest.mark.parametrize('fault', ['missing', 'duplicate', 'above', 'blocker', 'model', 'unknown',
                                   'floor_only', 'undirected', 'omitted_interval', 'missing_policy'])
def test_continuous_coverage_vetoes(continuous, fault):
    scene, target, source, _ = continuous
    first = scene['supports'][0]
    if fault == 'missing':
        del first['support_valid']
    elif fault == 'duplicate':
        scene['supports'].append(first)
    elif fault == 'above':
        first.update(lower=[0., 0., .81], upper=[.3, 1., .81], z_container=.81, settlement_m=.025)
    elif fault == 'blocker':
        scene['blocked'].append(dict(lower=[.5, .5, .79], upper=[.6, .6, .81]))
    elif fault == 'model':
        scene['placed'][0]['collision']['pose']['translation'][0] = 2.
    elif fault == 'unknown':
        del scene['clearance_columns']
    elif fault == 'floor_only':
        del scene['clearance_columns']
        scene['supports'].append(dict(lower=[.7, 0., .5], upper=[1.1, 1., .5], z_container=.5,
                                      observed=True, authority=source, floor_only=True))
    elif fault == 'undirected':
        del first['measured_direction']
    elif fault == 'omitted_interval':
        del target['predicted_settlement_interval_m']
    else:
        del scene['support_policy']
    with pytest.raises(ValueError):
        support(*continuous)


@pytest.mark.parametrize('engine', ['newton', 'isaaclab', 'mujoco'])
def test_research_mode_preserves_execution_requirements(engine):
    record = dict(engine=engine, sensors='both', start_authorized=True)
    measured = mode_of(record)
    truth = mode_of(dict(record,size_source='simulation_truth'))
    assert truth.endswith('_pickup_truth') and truth != measured
    assert REQUIRED[truth] == REQUIRED[measured]


def test_connected_occupancy_is_distinct_from_bearing_support():
    from chain_planes import region_summary
    patch = dict(lower=[-1, 0], upper=[0, 1], z_container=.75)
    scene = dict(surface_origin_xy=[-1, 0], surface_pitch_m=1.,
                 supports=[patch, dict(patch, upper=[1, 1], non_bearing=True)],
                 placed=[dict(lower=[-1, 0], upper=[1, 1])])
    result = region_summary([(0, 0, .75), (1, 0, .75), (2, 0, .75)], scene)
    assert result['largest_occupied_regions'] == [dict(
        columns=3, z_m=.75, over_prior_footprint=2, in_policy_support=1)]
