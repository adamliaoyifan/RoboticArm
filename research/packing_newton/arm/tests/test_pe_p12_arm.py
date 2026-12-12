"""Geometry controls only. No generated trajectory is a production decision."""

from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest

from packing_newton.arm import replay
from packing_newton.arm.kinematics import S20
from packing_newton.arm.trajectory import samples


@pytest.fixture(scope="module")
def model():
    return S20(xml())


def xml():
    root = Path(__file__).resolve().parents[4]
    return (root/"src/luggage_planning/data/reachability_ikfast/elfin_s20_kinematics.urdf").read_text()


def control(model):
    pose = [1., -1.5, -.5, 1., 1., 0.]
    held = np.eye(4)
    held[2, 3] = .25
    legs, reference = [], {}
    for i, phase in enumerate(("pick", "carry", "retreat")):
        finish = [pose[0]+.12, *pose[1:]]
        knots = [dict(positions=q, time_from_start_ns=t) for q, t in ((pose, 0), (finish, 101000000))]
        legs.append(dict(name=phase, phase=phase, joint_names=list(model.joint_names), knots=knots))
        reference[phase] = [{k: t.tolist() for k, t in model.fk(q).items()} for q in (pose, finish)]
        pose = finish
    release = np.array(reference["carry"][-1]["suction_contact_frame"]) @ held
    far = np.eye(4)
    far[0, 3] = 4.
    return dict(candidate_id="control", production_approved=True, plan_digest="control",
                certificate_id="control", preset_release="not_evaluated", urdf_xml=xml(),
                urdf_sha256=sha256(xml().encode()).hexdigest(), legs=legs, reference_fk=reference,
                base_from_release_box=release.tolist(), tool_from_payload=held.tolist(),
                base_from_pick_box=far.tolist(), base_from_settled_box=far.tolist(),
                payload_size=[.01]*3, allowed_contacts=[],
                link_bounds=[dict(link="suction_panel", link_from_box=np.eye(4).tolist(), size=[.01]*3)],
                obstacles=[dict(name="old", base_from_box=far.tolist(), size=[.01]*3)])


def test_original_knots_and_grid(model):
    case = control(model)
    path = list(samples(case["legs"]))
    assert len(path) == 78
    assert sum(point.knot is not None for point in path) == 6
    assert replay(case, model)["ok"]


def test_production_and_limit_refusals(model):
    case = control(model)
    assert replay(dict(case, production_approved=False), model)["reason"] == "production_rejected"
    case["legs"][0]["knots"][0]["positions"][0] = 7.
    assert replay(case, model)["reason"] == "joint_limit"


@pytest.mark.parametrize("phase,link,obstacle", [("pick", "suction_panel", "old"),
                                                ("carry", "payload", "door"),
                                                ("retreat", "suction_panel", "old")])
def test_first_contacts(model, phase, link, obstacle):
    case = control(model)
    if link == "payload":
        tf = case["base_from_release_box"]
    else:
        tf = case["reference_fk"][phase][-1]["suction_panel"]
    case["obstacles"] = [dict(name=obstacle, base_from_box=tf, size=[.001]*3)]
    result = replay(case, model)
    assert result["reason"] == "collision_bound"
    assert result["phase"] == phase and result["contact"]["link"] == link


def test_unreachable_release_and_wrong_fk(model):
    case = control(model)
    case["base_from_release_box"][0][3] += 5.
    assert replay(case, model)["reason"] == "release_target_missed"
    case["reference_fk"]["pick"][0]["elfin_link1"][0][3] += .002
    assert replay(case, model)["reason"] == "fk_mismatch"
