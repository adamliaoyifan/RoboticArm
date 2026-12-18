from dataclasses import asdict
from types import SimpleNamespace

import pytest
from luggage_msgs.srv import RemovePickupBoxV1 as Remove
from luggage_newton.entity import Cargo, Phase
from luggage_newton.removal import RemovalService, supported
from luggage_newton.session import Session


@pytest.fixture
def setup(tmp_path):
    cargo = Cargo(42)
    arrival = cargo.spawn()
    session = Session("fixture", 42, 10000000)
    session.seq = 50
    session.pickup = dict(session.packet("state", 50), arrival=asdict(arrival), contacts=2,
                          pose=[0., 0., 1., 0., 0., 0., 1.])
    deck = dict(release=session.pickup["pose"][:])
    published = []
    pickup = SimpleNamespace(cargo=cargo, publish=lambda: published.append(pickup.cargo.current))

    def commit(op, identity, pending, transaction):
        assert op == "clear" and identity == arrival and not pending.bodies
        refusal = transaction.prepare(session, deck)
        if not refusal:
            transaction.confirm(dict(session.packet("entity_ack", 50), bodies=[],
                                     operation=op, arrival=asdict(identity)))
        return refusal

    pickup.commit = commit
    service = RemovalService(pickup, tmp_path)
    req = Remove.Request(request_id="skip:remove", arrival_id="lot:1", expected_box_id=arrival.model_name,
                         owner_token="7:lot:1:digest", budget_s=2.)
    return service, req, session, deck, published


def test_removal_replay_after_next_arrival_cannot_clear_it(setup):
    service, req, session, _, published = setup
    result = service.handle(req, Remove.Response())
    assert result.success and result.pickup_clear_confirmed and len(result.receipt_id) == 64
    assert result.removed_box_id == req.expected_box_id
    fresh = service.pickup.cargo.spawn()
    assert service.handle(req, Remove.Response()) == result
    req.owner_token = "8:lot:1:digest"
    assert "REBOUND" in service.handle(req, Remove.Response()).reason
    req.request_id = "next"
    assert not service.handle(req, Remove.Response()).success
    assert service.pickup.cargo.current == fresh and published == [None]


@pytest.mark.parametrize("fault", ["owner", "budget", "expired", "held", "stale", "clock", "missing",
                                   "contact", "offset", "yaw", "nan", "rotation"])
def test_removal_refusals_keep_body_and_publication(setup, fault):
    service, req, session, _, published = setup
    if fault == "owner":
        req.owner_token = "7:other:digest"
    elif fault == "budget":
        req.budget_s = 31.
    elif fault == "expired":
        req.budget_s = 1e-10
    elif fault == "held":
        service.pickup.cargo.phase = Phase.HELD
    elif fault == "stale":
        session.pickup["arrival"]["generation"] += 1
    elif fault == "clock":
        session.seq += 1
    elif fault == "missing":
        session.pickup = None
    elif fault == "contact":
        session.pickup["contacts"] = 0
    elif fault == "offset":
        session.pickup["pose"][0] = .021
    elif fault == "yaw":
        session.pickup["pose"][5:] = [1., 0.]
    elif fault == "nan":
        session.pickup["pose"][1] = float("nan")
    elif fault == "rotation":
        session.pickup["pose"][6] = 0.
    result = service.handle(req, Remove.Response())
    assert result.reason and not result.success and not result.pickup_clear_confirmed
    assert not published and service.pickup.cargo.current.model_name == req.expected_box_id


def test_unconfirmed_mutation_stays_unresolved(setup):
    service, req, session, deck, published = setup
    def lost(op, identity, pending, transaction):
        assert not transaction.prepare(session, deck)
        raise ConnectionError("lost ack")
    service.pickup.commit = lost
    with pytest.raises(ConnectionError):
        service.handle(req, Remove.Response())
    assert "UNRESOLVED" in service.handle(req, Remove.Response()).reason
    assert not published and service.pickup.cargo.current


def test_rotation_sign(setup):
    _, _, session, deck, _ = setup
    session.pickup["pose"][-1] = -1.
    assert supported(session.pickup["pose"], deck["release"])
