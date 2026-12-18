import csv
import os
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from spatial import band, rows


def classify():
    assert Path("native.u8").read_bytes() == Path("bounded.u8").read_bytes()
    for name in ("native", "bounded"):
        d = np.loadtxt(name + ".csv", delimiter=",", skiprows=1, dtype=np.int64)
        base = np.loadtxt("base10.csv", delimiter=",", skiprows=1, dtype=np.int64)
        assert np.array_equal(d[:, :5], base[:, :5])
    rays = defaultdict(list)
    events = np.loadtxt("targets.txt", dtype=int)
    with open("rays.csv") as fp:
        lines = list(csv.DictReader(fp))
    assert len(events) == len(lines)
    for row, ident in zip(lines, events):
        assert [int(row[k]) for k in ("frame", "index", "cell", "z")] == list(ident)
        rays[int(row["cell"]), int(row["frame"])].append(row)
    x, y, z = np.loadtxt("layer10.txt", dtype=int).T
    cols = y * 65 + x
    states = np.fromfile("bounded.states", "u1").reshape(708, -1)
    rec = np.load(Path(os.environ["E"]) / "range-audit.npz")
    erased = np.where((rec["label"] == "cleared") & band)[0]
    result = []
    names = ["Grazing", "Uncertain", "Through", "Penetrating"]

    def details(i, t):
        values = rays[i, t]
        win = max(values, key=lambda r: int(r["kind"]))
        assert all(r["selected"] == win["kind"] for r in values)
        kind = int(win["kind"])
        old = int(win["old"])
        nearby = int(win["near_hit"])
        partial = int(win["contested"])
        label = (
            names[kind]
            if kind >= 0
            else ("no_prior" if np.isnan(float(win["prior_mm"])) else "uncorroborated")
        )
        if not old:
            decision = "already_free"
        elif kind == 0:
            decision = "hold_grazing"
        elif kind in (1, 2) and nearby:
            decision = "hold_neighbor"
        else:
            decision = "half_miss" if partial else "full_miss"
        col = states[:, np.where(cols == i)[0][0]]
        assert old == int(t > 0 and col[t - 1] == 2)
        if decision.startswith("hold"):
            assert col[t] == 2
        return {
            "frame": t,
            "rays": len(values),
            "ties": sum(v["kind"] == win["kind"] for v in values),
            "old": old,
            "prior_mm": win["prior_mm"],
            "corroborated": win["broad"],
            "flat": win["flat"],
            "kind": label,
            "any_under": max(int(v["under"]) for v in values),
            "any_override": max(int(v["override"]) for v in values),
            "near_hit": nearby,
            "contested": partial,
            "action": decision,
            "after": int(col[t]),
        }

    for i in erased:
        t = int(rec["last_clear"][i])
        j = np.where(cols == i)[0][0]
        s = states[:, j]
        clears = np.where((s[1:] == 1) & (s[:-1] == 2))[0] + 1
        row = {
            "cell": i,
            "x": i % 65,
            "y": i // 65,
            "z": z[j],
            "final": int(s[-1]),
            "clear_count": len(clears),
        }
        row.update(details(i, t))
        last = details(i, clears[-1]) if len(clears) else {k: "" for k in details(i, t)}
        row.update({"last_" + k: v for k, v in last.items()})
        result.append(row)
    assert len(result) == 264
    rows("branches.csv", result)
    for name, entries, p in [
        ("original_frame", result, ""),
        ("last_all", [q for q in result if q["clear_count"]], "last_"),
        (
            "last_still_free",
            [q for q in result if q["final"] == 1 and q["clear_count"]],
            "last_",
        ),
    ]:
        print(name, len(entries))
        for key in (
            "kind",
            "corroborated",
            "flat",
            "any_under",
            "any_override",
            "action",
            "after",
        ):
            print(key, dict(Counter(r[p + key] for r in entries)))
    print("final count", Counter(r["final"] for r in result))
    print(
        "original_frame by end state",
        Counter((r["action"], r["final"]) for r in result),
    )
    print("never cleared", Counter(r["final"] for r in result if not r["clear_count"]))
    print(
        "total rays",
        len(lines),
        "miss frames",
        len(rays),
        "overrides",
        sum(int(r["override"]) for r in lines),
    )


if __name__ == "__main__":
    classify()
