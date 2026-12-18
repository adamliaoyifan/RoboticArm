import json

import pytest

from luggage_newton.runtime_audit import check_counts


def test_two_scenes_three_arrivals_and_extra_calls(tmp_path):
    hello = dict(epoch=42, loaded={"A": 1}, pickup_loaded={"A": 1, "B": 2})
    counts = dict(epoch=42, models=2, meshes=3, solvers=4, intersections=0, exports=0)
    path = tmp_path / "runtime_counts.json"
    path.write_text(json.dumps(counts))
    assert check_counts(tmp_path, hello, 3) == counts
    for key in counts:
        path.write_text(json.dumps({**counts, key: counts[key] + 1}))
        with pytest.raises(ValueError, match="unexpected runtime"):
            check_counts(tmp_path, hello, 3)
