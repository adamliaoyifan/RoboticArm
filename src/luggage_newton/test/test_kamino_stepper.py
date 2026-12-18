from contextlib import contextmanager
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest


@pytest.fixture
def device(monkeypatch):
    events = []
    recording = None

    @contextmanager
    def capture():
        nonlocal recording
        recording = SimpleNamespace(graph=[])
        yield recording
        recording = None

    def integrate(solver, current, after, control, contacts, info):
        recording.graph.append(("solve", current, after))

    pending = []

    def launch(graph, stream=None):
        for op in graph:
            if op[0] == "copy":
                pending.append(op)
            else:
                events.append((*op, stream))

    def sync():
        for _, dest, src in pending:
            dest.value = src.value
        pending.clear()
        events.append(("sync",))

    main = SimpleNamespace(wait_stream=lambda stream: events.append(("join", stream)))
    side = SimpleNamespace(wait_stream=lambda stream: events.append(("start", stream)))
    monkeypatch.setitem(sys.modules, "warp", SimpleNamespace(
        empty_like=lambda *a, **k: counter(None), synchronize_stream=sync,
        copy=lambda d, s, **kwargs: recording.graph.append(("copy", d, s)),
        ScopedCapture=capture, capture_launch=launch, get_stream=lambda: main))
    monkeypatch.setitem(sys.modules, "drop_newton", SimpleNamespace(
        step=integrate, build_solver=lambda *_: object()))
    monkeypatch.setitem(sys.modules, "swept_contacts", SimpleNamespace(SweptContacts=None))
    path = Path(__file__).resolve().parents[3] / "research/packing_newton/devices/pickup_island.py"
    spec = spec_from_file_location("pickup_island", path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)

    def build(n):
        model = SimpleNamespace(state=lambda: SimpleNamespace(clear_forces=lambda: None, body_q=counter(object()), body_qd=counter(object())), control=object)
        contacts = SimpleNamespace(rigid_contact_count=counter(n), rigid_contact_max=4)
        narrow = SimpleNamespace(triangle_pairs_count=counter(8), max_triangle_pairs=8,
                                 global_contact_reducer=SimpleNamespace(ht_insert_failures=counter(0)))
        pipeline = SimpleNamespace(narrow_phase=narrow, contacts=lambda: contacts,
                                   collide=lambda state, _: recording.graph.append(("collision", state)))
        ccd = SimpleNamespace(add=lambda state, _: recording.graph.append(("sweep", state)))
        return module.KaminoStepper(model, pipeline, ccd, {})

    return module, build, events, main, side


def counter(value):
    item = SimpleNamespace(value=value)
    item.numpy = lambda: [item.value]
    return item


def test_graph_buffers_follow_each_step(device):
    _, build, events, _, _ = device
    stepper = build(4)
    assert not events
    for _ in range(5):
        before, after = stepper.current, stepper.after
        assert stepper.advance() == 4
        assert events[-5:] == [("collision", before, None), ("sweep", before, None), ("sync",),
                               ("solve", before, after, None), ("sync",)]
        assert stepper.pose.value is after.body_q.value and stepper.twist.value is after.body_qd.value
        assert stepper.current is after and stepper.after is before
    assert len(events) == 25


def test_two_independent_models_join_before_readback(device):
    module, build, events, main, side = device
    released, pickup = build(4), build(2)
    released.advance()
    events.clear()
    for _ in range(3):
        a, b = released.current, pickup.current
        assert module.advance_pair(released, pickup, side) == (4, 2)
        assert events == [
            ("collision", a, None), ("sweep", a, None),
            ("collision", b, None), ("sweep", b, None), ("sync",),
            ("start", main), ("solve", a, released.current, None),
            ("solve", b, pickup.current, side), ("join", side), ("sync",)]
        assert released.after is a and pickup.after is b
        events.clear()


@pytest.mark.parametrize("overflow", ["contacts", "triangles", "hash"])
@pytest.mark.parametrize("target", ["single", "released", "pickup"])
def test_overflow_stops_before_solve_and_swap(device, overflow, target):
    module, build, events, _, side = device
    released, pickup = build(4), build(1)
    a, b = released.current, pickup.current
    stepper = pickup if target == "pickup" else released
    narrow = stepper.pipeline.narrow_phase
    if overflow == "contacts":
        stepper.contacts.rigid_contact_count.value = 5
    elif overflow == "triangles":
        narrow.triangle_pairs_count.value = 9
    else:
        narrow.global_contact_reducer.ht_insert_failures.value = 1
    with pytest.raises(RuntimeError, match="capacity exceeded"):
        if target == "single":
            released.advance()
        else:
            module.advance_pair(released, pickup, side)
    assert all(e[0] in ("collision", "sweep", "sync") for e in events)
    assert released.current is a and pickup.current is b


def test_clear_releases_solver_after_membership_ack_before_next_request(device):
    import weakref
    from luggage_newton.session import Session

    module, build, _, _, _ = device
    session = Session("carryon-A", 21, 10000000)
    island = module.PickupIsland.__new__(module.PickupIsland)
    island.cargo = module.released_fixture(21)
    island.first = island.cargo.current
    island.cargo.finalize(island.first)
    arrival = island.cargo.spawn()
    island.active = build(2)
    previous = weakref.ref(island.active)
    request = dict(session.packet("entity", 7), operation="clear",
                   arrival=vars(arrival), bodies=[vars(island.first)])
    session.seq = 7
    receipts = []

    def acknowledge(packet):
        assert island.active is None and previous() is not None
        assert island.cargo.bodies == (island.first,)
        receipts.append(packet)

    with pytest.raises(ValueError, match="stale arrival"):
        island.respond(dict(request, arrival=vars(island.first)), session, acknowledge)
    assert not receipts and previous() is island.active
    island.respond(request, session, acknowledge)
    assert receipts == [dict(request, kind="entity_ack")]
    assert previous() is None
