import json

import pytest

from score import expected_cases, score


@pytest.fixture
def batches(tmp_path):
    for group in ("legacy", "study"):
        folder = tmp_path / group
        for side in ("reference", "candidate"):
            for run in range(1, 6):
                dest = folder / f"{side}-{run}"
                dest.mkdir(parents=True)
                with (dest / "cases.jsonl").open("w") as log:
                    for case in sorted(expected_cases(group)):
                        row = dict(case=case, mode="time", count=100, size=128,
                                   batch_ns=100 if side == "reference" else 110)
                        print(json.dumps(row), file=log)
    return tmp_path


def test_threshold_per_payload(batches):
    results = list(score(batches))
    assert len(results) == 34 and all(row["passed"] for row in results)
    for run in (1, 2, 3):
        path = batches / "legacy" / f"candidate-{run}" / "cases.jsonl"
        a, b = path.read_text().splitlines()
        path.write_text(json.dumps(dict(json.loads(a), batch_ns=111)) + "\n" + b + "\n")
    assert sum(not row["passed"] for row in score(batches)) == 1


@pytest.mark.parametrize("damage", [dict(case="unknown"), dict(size=0), dict(size=129),
                                    dict(count=99), dict(batch_ns=-1), dict(batch_ns=0.5)])
def test_unusable_run(batches, damage):
    path = batches / "legacy/candidate-1/cases.jsonl"
    a, b = path.read_text().splitlines()
    path.write_text(json.dumps(dict(json.loads(a), **damage)) + "\n" + b + "\n")
    with pytest.raises(ValueError):
        list(score(batches))


def test_missing_batch(batches):
    path = batches / "study/candidate-5/cases.jsonl"
    path.rename(path.with_suffix(".incomplete"))
    with pytest.raises(FileNotFoundError):
        list(score(batches))
