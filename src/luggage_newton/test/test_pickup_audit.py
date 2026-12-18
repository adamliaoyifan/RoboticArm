from copy import deepcopy

import pytest

from luggage_newton.pickup_audit import intervals
from luggage_newton.session import Session


def test_membership_covers_every_step_and_rejects_reordered_receipts():
    session = Session("fixture", 42, 5000000)
    def arrival(n):
        return dict(model_name=f"carryon_42_{n}", generation=n)
    events = [dict(session.packet("entity_ack", t), operation=op, arrival=arrival(n),
                   bodies=[arrival(1)] + ([arrival(n)] if op == "spawn" else []))
              for t, op, n in [(0, "finalize", 1), (0, "spawn", 3), (5, "clear", 3),
                               (5, "spawn", 5), (12, "clear", 5)]]
    first, spans = intervals(session, events, 15)
    assert first.generation == 1
    assert [(start, end, a.generation) for start, end, a in spans] == [(0, 5, 3), (5, 12, 5)]
    for key, value in [("seq", 0), ("arrival", arrival(5)), ("operation", "spawn"),
                       ("bodies", []), ("epoch", 99)]:
        wrong = deepcopy(events)
        wrong[2][key] = value
        with pytest.raises(ValueError):
            intervals(session, wrong, 15)
    with pytest.raises(ValueError):
        intervals(session, events[:-1], 15)
