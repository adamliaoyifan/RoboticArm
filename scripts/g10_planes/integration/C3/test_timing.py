import pytest
from timing import samples, compare


def test_duration_limits():
    assert compare('P1-B', [100] * 5, [110] * 5)['passed']
    assert not compare('P1-B', [100] * 5, [111] * 5)['passed']
    assert not compare('P1-B', [100] * 5, [100] * 4 + [10_000_000_001])['passed']
    assert compare('restore', [100] * 5, [100] * 4 + [10_000_000_001])['passed']
    with pytest.raises(AssertionError):
        compare('restore', [1] * 5, [1] * 4)


def test_invalid_workload(tmp_path):
    data = tmp_path / 'measurements.jsonl'
    expected = {'P3-A': {'count': 6}}
    valid = '{"group":"P3-A","count":6,"ns":12}\n'
    data.write_text(valid)
    assert samples(tmp_path, expected) == {'P3-A': 12}
    for changed in ('', valid * 2, valid.replace('6', '7'), valid.replace('12', '0')):
        data.write_text(changed)
        with pytest.raises(AssertionError):
            samples(tmp_path, expected)
