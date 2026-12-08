"""Frozen membership is reusable without changing spatial coverage order."""
from types import SimpleNamespace

from luggage_planning.joint_operation.placement_coverage import (
    group_placements_by_region, progressive_placements,
)


def placement(i, region, z=0.):
    return SimpleNamespace(slot_id=str(i), region=region,
        container_from_box=SimpleNamespace(translation=(i % 7, i % 3, z)))


def test_groups_preserve_identity_duplicates_and_progressive_order():
    rows = [placement(i, i % 4) for i in range(35)]
    rows.insert(9, rows[0])  # Indexing must not perform implicit deduplication.
    groups = group_placements_by_region(iter(rows), lambda p: p.region)
    assert list(groups) == [0, 1, 2, 3]
    for key, members in groups.items():
        legacy = tuple(p for p in rows if p.region == key)
        assert tuple(map(id, members)) == tuple(map(id, legacy))
        assert tuple(map(id, progressive_placements(members))) == tuple(
            map(id, progressive_placements(legacy)))


def test_repeated_lookups_do_not_reclassify_layer():
    rows = [placement(i, i % 16) for i in range(512)]
    calls = []
    def classify(row):
        calls.append(row.slot_id)
        return row.region
    groups = group_placements_by_region(rows, classify)
    assert len(calls) == len(rows)
    for _ in range(100):
        for key in range(16):
            assert len(groups[key]) == 32
        assert groups.get('missing', ()) == ()
    assert len(calls) == len(rows)


def test_layer_indexes_are_independent_even_with_identical_region_keys():
    floor = [placement(1, 0), placement(2, 0)]
    upper = [placement(3, 0, 1.)]
    a = group_placements_by_region(floor, lambda p: p.region)
    b = group_placements_by_region(upper, lambda p: p.region)
    assert a[0] == tuple(floor)
    assert b[0] == tuple(upper)
    assert group_placements_by_region((), lambda p: p.region) == {}
