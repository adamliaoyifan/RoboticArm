import copy
from luggage_packing.placement_layout import annotate_layout_expansion
from luggage_packing.placement_solver import _candidate_sort_key


def test_compactness_uses_observed_columns_but_does_not_override_depth_or_floor():
    surface = dict(state=[['occupied','free'],['free','unknown']],
        height=[[.2,0.],[0.,0.]], resolution=.1, origin_local=[0.,0.], inner_size=[.2,.2,1.])
    rows = [dict(candidate_id='far', center_container=[.15,.15,.1], footprint=[.1,.1],
                 support_layer_z=0., depth_m=.2),
            dict(candidate_id='adjacent', center_container=[.15,.05,.1], footprint=[.1,.1],
                 support_layer_z=0., depth_m=.2)]
    original = copy.deepcopy(surface)
    annotate_layout_expansion(rows, surface)
    assert sorted(rows, key=_candidate_sort_key)[0] is rows[1]
    rows[0]['depth_m'] = .3
    assert sorted(rows, key=_candidate_sort_key)[0] is rows[0]
    rows[0]['support_layer_z'] = .2
    assert sorted(rows, key=_candidate_sort_key)[0] is rows[1]
    assert surface == original and all('feasible' not in r for r in rows)


def test_unknown_and_floor_do_not_invent_an_occupied_layout():
    surface = dict(state=[['unknown','occupied']], height=[[.2,0.]],
                   resolution=.1, origin_local=[0.,0.], inner_size=[.1,.2,1.])
    row = dict(center_container=[.05,.05,.1], footprint=[.1,.1])
    annotate_layout_expansion([row], surface)
    assert 'detail' not in row
