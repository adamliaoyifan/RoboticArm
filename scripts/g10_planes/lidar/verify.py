import csv
from collections import Counter
from pathlib import Path

import numpy as np

from spatial import band, elev, s

assert Path("native.u8").read_bytes() == Path("bounded.u8").read_bytes()
with open("branches.csv") as fp:
    branches = list(csv.DictReader(fp))
with open("conflicts.csv") as fp:
    conflicts = list(csv.DictReader(fp))
assert len(branches) == 264 and len(conflicts) == 123
assert Counter(q["kind"] for q in branches) == {
    "Uncertain": 33,
    "Grazing": 227,
    "Through": 2,
    "uncorroborated": 2,
}
assert sum(int(q["final"]) == 2 for q in branches) == 236
assert sum(int(q["corroborated"]) for q in branches) == 262
assert Counter(q["label"] for q in conflicts) == {
    "edge_dual": 8,
    "edge_unresolved": 86,
    "interior_unresolved": 29,
}
assert {int(q["cell"]) for q in branches}.isdisjoint(int(q["cell"]) for q in conflicts)
assert np.array_equal(
    np.where(band & elev["conflict"])[0], np.array([int(q["cell"]) for q in conflicts])
)
for name, n in [("base10", 536), ("rec20", 738), ("bounded", 772)]:
    v = np.load(name + "-fixed.npz")
    assert len(v["kept"]) == 834 and sum(v["kept"]) == n
assert np.all(s >= 0.6)
assert np.loadtxt("targets.txt").shape == (4674, 4)
print("verified: maps, fixed locations, beam IDs, conflict classes, counts and range")
