import socket

import pytest

from luggage_newton.session import Session, exclusive_world, receive, send


def test_exclusive_world():
    with exclusive_world(), pytest.raises(RuntimeError, match="occupied"):
        with exclusive_world():
            pytest.fail("second world started")
    with exclusive_world():
        pass


@pytest.mark.parametrize("key,value", [
    ("epoch", 41), ("seq", 0), ("seq", 2), ("dt_ns", 0), ("schema", 2),
    ("world", "other"), ("sim_ns", 1), ("kind", "step"), ("seq", True),
])
def test_bad_receipt_is_terminal(key, value):
    a, b = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with a, b:
        session = Session("cell", 42, 5000000)
        send(b, {**session.packet("state", 1), key: value})
        with pytest.raises(ValueError):
            session.advance(a)
        assert receive(b)["seq"] == 1
        with pytest.raises(RuntimeError):
            session.advance(a)


def test_disconnect_and_timeout_do_not_retry():
    for connected in (False, True):
        a, b = socket.socketpair(type=socket.SOCK_SEQPACKET)
        with a, b:
            if not connected:
                b.close()
            a.settimeout(.01)
            session = Session("cell", 42, 5000000)
            with pytest.raises(OSError):
                session.advance(a)
            with pytest.raises(RuntimeError):
                session.advance(a)


def test_ack_only_advances_one_step():
    session = Session("cell", 42, 10000000)
    a, b = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with a, b:
        for i in range(1, 4):
            send(b, session.packet("state", i))
            assert session.advance(a)["sim_ns"] == i * 10000000
            assert receive(b) == session.packet("step", i)


def test_changed_module_origin_rejected(monkeypatch, tmp_path):
    import json
    import subprocess
    from luggage_newton.inputs import runtime

    modules = [["1.6.1", "/foreign/newton/__init__.py"], ["1.17.0", "/foreign/warp/__init__.py"]]
    monkeypatch.setattr(subprocess, "check_output", lambda *a, **kw: json.dumps(modules))
    with pytest.raises(ValueError, match="module"):
        runtime(tmp_path, tmp_path / "env/bin/python")


def test_previous_world_receipt_cannot_advance_new_epoch():
    first = Session("carryon-A", 77, 5000000)
    restarted = Session("carryon-A", 78, 5000000)
    a, b = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with a, b:
        send(b, first.packet("state", 1))
        with pytest.raises(ValueError):
            restarted.advance(a)
        assert restarted.seq == 0
