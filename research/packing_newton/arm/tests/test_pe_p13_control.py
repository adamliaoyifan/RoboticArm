"""Controller fault controls share the P12 geometric control trajectory."""

import pytest

from packing_newton.devices import FAULTS, SimulationController
from test_pe_p12_arm import control, model


def session_case(model):
    constraints = {name: dict(trajectory=.001, goal=.001) for name in model.joint_names}
    return dict(control(model), controller=dict(joints=list(model.joint_names), constraints=constraints),
                controller_sha256="control")


@pytest.mark.parametrize("fault", FAULTS)
def test_fault_latches_and_no_second_placement(model, fault):
    case = session_case(model)
    session = SimulationController("fault")
    result = session.execute(case, fault=fault)
    assert not result["ok"] and result["reason"] == fault
    assert result["events"][-1]["event"] == "stop"
    if fault == "feedback_lost":
        assert result["holding"] is None
    if fault == "duplicate_release":
        assert sum(e["event"] == "released" for e in result["events"]) == 1
    assert session.execute(case)["reason"] == "stopped"


def test_independent_world_and_feedback(model):
    case = session_case(model)
    first = SimulationController("A")
    second = SimulationController("B")
    first.cancel()
    assert first.execute(case)["reason"] == "cancel"
    result = second.execute(case)
    assert result["ok"] and not result["holding"]
    assert [e["event"] for e in result["events"]] == ["attached", "released"]
    frames = result["feedback"]
    assert len(frames) == 78
    assert all(a["t_s"] <= b["t_s"] for a, b in zip(frames, frames[1:]))
    assert max(max(e["error_rad"]) for e in frames) < .001
    assert all(("base_from_payload" in e) == e["holding"] for e in frames)
    assert second.execute(case)["reason"] == "duplicate_plan"
    assert first.clock_s == 0


def test_rejected_plan_and_namespace_are_closed(model):
    with pytest.raises(ValueError):
        SimulationController("/elfin_arm_controller")
    session = SimulationController("simulation")
    assert session.execute(dict(session_case(model), production_approved=False))["reason"] == "production_rejected"
