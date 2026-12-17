"""Paired native query cost and absolute fixed-height budget."""

import json
from pathlib import Path
import numpy as np


def read(name):
    data = json.loads((Path(name) / "peak.json").read_text())
    return sum(row["seconds"] for row in data.values()), float(
        (Path(name) / "peak_rss").read_text()
    )


ratio = np.array([np.divide(read("C" + i), read("P" + i)) for i in "12345"])
absolute = [float((Path("C" + i) / "elapsed").read_text()) for i in "12345"]
median = np.median(ratio, axis=0)
mad = np.median(abs(ratio - median), axis=0)
Path("metrics.json").write_text(
    json.dumps(
        dict(
            native_ratios=ratio.tolist(),
            median=median.tolist(),
            mad=mad.tolist(),
            fixed_seconds=absolute,
        )
    )
)
limits = np.array([1.10, 1.15])
assert np.all(abs(median - limits) >= mad), "not_evaluated"
assert np.all(median <= limits) and max(absolute) <= 30
