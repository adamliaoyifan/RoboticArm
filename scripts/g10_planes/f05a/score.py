"""References enter only this process, after all outputs are durable."""

import gzip
import json
from pathlib import Path
import sys

import numpy as np

root = Path.home() / "RoboticArm-master/docs/status/evidence/g10-planes-g6"
folder = Path(sys.argv[1])
peak = json.loads((folder / "peak.json").read_text())
oracle = json.loads((root / "plan-v3/initial/result.json").read_text())["cases"]
expected = json.loads((root / "height-envelope/peak1.json").read_text())


def check(name, count, outside, native):
    summary = peak[name]
    assert (summary["count"], summary["unique"], summary["accepted"]) == (count, count // 2, 0)
    assert summary["reasons"]["unknown_above_floor"] == count - outside
    assert summary["reasons"].get("outside_hull", 0) == outside
    if not (folder / "result.json").exists():
        assert sys.argv[2:] == ["peak"]
        return
    case = json.loads((folder / "result.json").read_text())[name]
    assert case["peak"] == dict(expected[name]["run3/clear_above_at_least_21"], gained=0)
    assert case["native"] == case["retained"] == native and not case["accepted"]
    assert case["level"] == 77 and case["tested"] == dict(A=11388, B=11274)[name]
    path = name + ".jsonl.gz"
    with gzip.open(root / "priors-r1948/fixed1" / path) as old, gzip.open(folder / path) as new:
        for i, (a, b) in enumerate(zip(old, new, strict=True)):
            if json.loads(a) != json.loads(b):
                (folder / "difference.json").write_text(
                    json.dumps(dict(index=i, expected=json.loads(a), actual=json.loads(b)))
                )
                raise AssertionError((name, i))
    assert i + 1 == case["tested"]
    data = np.load(folder / (name + ".npz"))
    reference = np.load(root / "plan-v3/initial" / (name + ".npz"))
    for key, target in oracle[name].items():
        np.testing.assert_allclose(data[key], reference[key], atol=1e-6, rtol=0)
        table = case["tables"][key]
        assert table["total"] == target["total"] and table["ge60"] == target["ge60"], (
            name,
            key,
            table,
        )
        assert len(table["top"]) == 8 and table["top"][0][0] == target["best_id"]
        assert abs(table["top"][0][1] - target["maximum"]) <= 1e-6
        if key.endswith("_ring4"):
            p = key[1]
            report = json.loads((folder / (name + "p" + p + "_report.json")).read_text())
            assert abs(report["planes"][p]["estimated"] - target["maximum"]) <= 1e-6
    print(name, case["peak"], case["retained"])


check("A", 64488, 0, 2947)
check("B", 68256, 30, 3446)
