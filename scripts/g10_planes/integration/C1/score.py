"""Compare the frozen five paired CDR batches without dropping slow samples."""
import json
from pathlib import Path
from statistics import median
import sys


def expected_cases(group):
    if group == "legacy":
        return {"4a25856c93", "0dc66dcceb"}
    types = {"BoxTopEstimate", "StudyEvidence", "StudyFace", "StudyResult",
             "StudySegment", "StudyView"}
    for service in ("ConfirmStudyFace", "PrepareStudy", "PrepareStudyCandidate",
                    "ReadStudyView", "SelectStudyFace"):
        types.update((service + "_Request", service + "_Response"))
    return {f"{cls}-{variant}" for cls in types for variant in ("default", "sample")}


def load(root, group, side, run):
    path = root / group / f"{side}-{run}" / "cases.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    cases = {row["case"]: row for row in rows}
    if len(rows) != len(cases) or set(cases) != expected_cases(group):
        raise ValueError(f"{path}: missing or duplicate payloads")
    if any(r["mode"] != "time" or r["count"] != 100 or
           any(type(r[k]) is not int or r[k] <= 0 for k in ("batch_ns", "size"))
           for r in rows):
        raise ValueError(f"{path}: incomplete timing batch")
    return cases


def score(root):
    for group in ("legacy", "study"):
        paired = {side: [load(root, group, side, i) for i in range(1, 6)]
                  for side in ("reference", "candidate")}
        for name in paired["reference"][0]:
            sizes = {run[name]["size"] for runs in paired.values() for run in runs}
            if len(sizes) != 1:
                raise ValueError(f"{name}: size changed")
            row = dict(group=group, case=name, size=sizes.pop())
            for side, runs in paired.items():
                samples = [run[name]["batch_ns"] for run in runs]
                row[side] = dict(samples_ns=samples, median_ns=median(samples),
                                 min_ns=min(samples), max_ns=max(samples))
            row["ratio"] = row["candidate"]["median_ns"] / row["reference"]["median_ns"]
            row["passed"] = row["ratio"] <= 1.1
            yield row


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    rows = list(score(folder))
    with (folder / "timing.json").open("x") as log:
        json.dump(rows, log, indent=2)
    failures = [r["case"] for r in rows if not r["passed"]]
    print(f"{len(rows)} payloads, over budget: {failures}")
    sys.exit(bool(failures))
