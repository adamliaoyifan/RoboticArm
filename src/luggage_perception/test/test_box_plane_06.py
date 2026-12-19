"""PR06 performance gates. The probe has already removed invalid observations."""
import json

import pytest

from luggage_perception.eval.box_plane_gate import ROLES, aggregate, evaluate, score_round


def windows(n=150):
    result = {}
    for role in ROLES:
        stamps = list(range(1, n + 1))
        result[role] = {
            "top_identity": {str(stamp): [1, "box", "world", "camera"] for stamp in stamps},
            "counts": {"G": n, "D": n, "V": 0, "YOLO": 220, "J": n, "O": 150},
            "stamps_ns": {"G": stamps[:], "G_with_tail": stamps[:], "J": stamps},
            "age_p95_ms": {"G": 250, "D": 400},
            "clock_jump": False, "identity_errors": 0, "seconds": 30,
            "ratios": {"G/J": 1 if n else None},
        }
    return result


@pytest.mark.parametrize("count,expected,stretch", [
    (149, "fail", False), (150, "pass", False), (210, "pass", True),
])
def test_unique_arrivals(count, expected, stretch):
    data = windows(count)
    for role in ROLES:
        data[role]["stamps_ns"]["G"].extend([1, 0, -1])
        data[role]["stamps_ns"]["G_with_tail"].append(999)
        data[role]["top_identity"]["999"] = [1, "box", "world", "camera"]
    result = score_round("S", data)
    assert result["status"] == expected
    assert result["7Hz"] is stretch
    assert result["values"]["orin"]["V"] == 0


def test_delivery_and_tail_do_not_change_arrival_rate():
    data = windows()
    planned = data["planning"]["stamps_ns"]
    planned["G"] = list(range(5, 155))
    planned["G_with_tail"] = planned["G"][:]
    assert score_round("S", data)["status"] == "fail"
    planned["G_with_tail"].append(1)
    assert score_round("S", data)["delivery"] == .98
    assert score_round("S", data)["status"] == "pass"
    planned["G"].pop()
    assert score_round("S", data)["status"] == "fail"


def test_same_cohort_and_age():
    data = windows()
    data["orin"]["ratios"]["G/J"] = .89
    assert score_round("S", data)["status"] == "fail"
    data["orin"]["ratios"]["G/J"] = .90
    data["planning"]["age_p95_ms"]["G"] += .01
    assert score_round("S", data)["status"] == "fail"


def test_both_references_and_minima():
    data = windows()
    data["parent"]["counts"]["V"] = 19
    data["base"]["counts"]["O"] = 158
    assert score_round("S", data)["status"] == "fail"
    data["base"]["counts"]["O"] = 157
    assert score_round("S", data)["status"] == "pass"
    data["parent"]["counts"]["V"] += 1
    assert score_round("S", data)["status"] == "fail"
    data["base"]["counts"]["D"] = 19
    assert score_round("S", data)["status"] == "not_evaluated"
    data["base"]["counts"]["D"] = 20
    data["orin"]["counts"]["D"] = 19
    assert score_round("S", data)["fatal"]


def test_four_joint_passes_cannot_hide_errors():
    good = score_round("S", windows())
    slow = score_round("S", windows(149))
    assert aggregate([good] * 4 + [slow])["status"] == "pass"
    assert aggregate([good] * 3 + [slow] * 2)["status"] == "fail"
    data = windows()
    data["orin"]["clock_jump"] = True
    assert aggregate([good] * 4 + [score_round("S", data)])["status"] == "not_evaluated"
    data["parent"]["identity_errors"] = 1
    assert aggregate([good] * 4 + [score_round("S", data)])["status"] == "fail"
    assert score_round("E", windows())["fatal"]


def test_campaign(tmp_path):
    campaign = {"S": [], "E": []}
    for scene in campaign:
        for i in range(5):
            entry = {}
            for role, summary in windows(150 if scene == "S" else 0).items():
                entry[role] = f"{scene}/{i}/{role}"
                folder = tmp_path / entry[role]
                folder.mkdir(parents=True)
                (folder / "summary.json").write_text(json.dumps(summary))
            campaign[scene].append(entry)
    path = tmp_path / "campaign.json"
    path.write_text(json.dumps(campaign))
    report = evaluate(path)
    assert report["performance"] == "pass"
    assert report["V_retention"] == "not_evaluated"
    campaign["S"][1] = campaign["S"][0]
    path.write_text(json.dumps(campaign))
    with pytest.raises(ValueError, match="repeated window"):
        evaluate(path)


@pytest.mark.parametrize("index,value", [(0, 2), (1, "other"), (2, "map"), (3, "rear")])
def test_cross_host_identity_without_planning_trace(index, value):
    data = windows()
    data["planning"]["top_identity"]["1"][index] = value
    result = score_round("S", data)
    assert result["status"] == "fail"
    assert result["fatal"] == "cross-host top identity"
    del data["planning"]["top_identity"]
    assert score_round("S", data)["status"] == "not_evaluated"
