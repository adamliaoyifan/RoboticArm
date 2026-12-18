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
    for invalid in [dict(support_ratio=1.), dict(support_authority='forged;')]:
        with pytest.raises(ValueError):
            support(scene, dict(target, **invalid), 'occ')
    with pytest.raises(ValueError):
        support(scene, target, 'other')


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
