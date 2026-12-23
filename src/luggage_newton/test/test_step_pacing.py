from types import SimpleNamespace

from luggage_newton import bridge
from luggage_newton.step_trace import iter_steps


def test_pickup_during_wait_does_not_start_an_early_step(monkeypatch, tmp_path):
    now = [0.]
    ticks, commits = [], []
    session = SimpleNamespace(identity={"dt_ns": 10000000}, seq=0)
    worker = SimpleNamespace(poll=lambda: None, wait=lambda **kwargs: 0)
    channel = SimpleNamespace(settimeout=lambda _: None)
    node = SimpleNamespace(create_publisher=lambda *_: SimpleNamespace(publish=lambda _: None),
                           count_publishers=lambda _: 1)
    node.create_service = lambda _, name, callback: setattr(node, "pause", callback)
    pending = []

    def spin(node, timeout_sec):
        if not ticks:
            node.pause(SimpleNamespace(data=False), SimpleNamespace())
        elif now[0] < .003:
            now[0] += min(timeout_sec, .003 - now[0])
            if now[0] == .003:
                pending.append("spawn")
        else:
            now[0] += timeout_sec

    def dispatch():
        if pending:
            commits.append((pending.pop(), session.seq, now[0]))

    def advance(channel, target):
        ticks.append(now[0])
        session.seq += 1
        return {"seq": session.seq, "sim_ns": session.seq * session.identity["dt_ns"]}

    session.advance = advance
    monkeypatch.setattr(bridge, "send", lambda *_: None)
    monkeypatch.setattr(bridge, "rclpy", SimpleNamespace(ok=lambda: True, spin_once=spin))
    monkeypatch.setattr(bridge, "time", SimpleNamespace(
        monotonic=lambda: now[0], monotonic_ns=lambda: round(now[0]*1e9),
        sleep=lambda dt: now.__setitem__(0, now[0]+dt)))
    session.packet = lambda *_: {}
    bridge.stream(node, channel, worker, tmp_path, session, 2, None, None, dispatch)
    assert commits == [("spawn", 1, .003)]
    assert ticks == [0., .01]
    assert [s["received_ns"] for s in iter_steps(tmp_path)] == [0, 10_000_000]
