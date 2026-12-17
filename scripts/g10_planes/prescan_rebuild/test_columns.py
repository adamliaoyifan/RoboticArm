import numpy as np
import pytest

from complete_columns import check_window, column_rows, diagnostic_copy, read_inputs
from interval import project


def test_historical_return_cannot_create_contact_or_erase_conflict():
    grid = np.ones((98, 1, 3), dtype=np.uint8)
    grid[0] = 0
    masks = project(grid, 77, 98)
    rows = list(column_rows(grid, grid, masks, masks.unknown, np.array([[.765, .005, np.nan]])))
    assert [r['livox_status'] for r in rows] == ['free_conflict', 'unverified', 'missing']
    assert not masks.contact.any()
    assert rows[2]['livox_height_m'] is None


def test_partial_cell_contact_and_missing_data():
    grid = np.ones((98, 1, 2), dtype=np.uint8)
    grid[76, 0, 0] = 2
    grid[1, 0, 1] = 0
    # Spans [5,20] mm in x. The first cell contributes 5 of 15 mm.
    record = dict(nominal_dimensions_wdh=[.01, .015, .21], center_container=[.0125, .005, .875],
        bottom_z_floor_relative_container_m=.77, grid_origin_xy_container=[0, 0],
        resolution_m=.01, unknown_columns=1, support_ratio=1/3, min_support_ratio=.6,
        case='P3-A', key='example', yaw=90, collision_map='original',
        reason='unknown_above_floor', accepted=False)
    _, row = check_window(record, project(grid, 77, 98))
    assert row['support_ratio'] == pytest.approx(1/3)
    assert row['insufficient_support'] and not row['production_accepted']
    assert row['unresolved_columns'] == 0 and row['observed_noncontact'] == 1
    grid[77, 0, 1] = 0
    _, row = check_window(record, project(grid, 77, 98))
    assert row['body_unknown'] == row['unresolved_columns'] == 1
    with pytest.raises(ValueError):
        check_window(dict(record, support_ratio=.6), project(grid, 77, 98))


def test_corrupt_native_input_refused(tmp_path):
    (tmp_path/'native.bin').write_bytes(b'wrong')
    with pytest.raises(ValueError, match='native.bin'):
        read_inputs(tmp_path, tmp_path/'p3.npz')


def test_delta_must_start_at_occupied_cell_and_never_mutate_original():
    original = np.array([2], dtype=np.uint8).reshape(1, 1, 1)
    delta = b'x,y,z,before,after\n0,0,0,2,1\n'
    copy = diagnostic_copy(original, delta)
    assert original.item() == 2 and copy.item() == 1
    with pytest.raises(ValueError):
        diagnostic_copy(copy, delta)
