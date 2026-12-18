import socket

import pytest
from luggage_newton.control import STATE, TARGET, update


@pytest.mark.parametrize("epoch,ns", [(32, 10000000), (31, 10000000), (32, 20000000)])
def test_controller_reply_binds_epoch_and_time(epoch, ns):
    host, cm = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, cm:
        state = dict(epoch=32, sim_ns=10000000, q=[.1]*6, dq=[.2]*6)
        cm.send(TARGET.pack(epoch, ns, *([.3]*6)))
        if epoch == 32 and ns == 10000000:
            assert update(host, state) == [.3]*6
        else:
            with pytest.raises(ValueError):
                update(host, state)
        assert STATE.unpack(cm.recv(256)) == (32, 10000000, *state["q"], *state["dq"])


def test_disconnected_controller_rejects_feedback():
    host, cm = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host:
        cm.close()
        with pytest.raises(ConnectionError):
            update(host, dict(epoch=32, sim_ns=10000000, q=[.1]*6, dq=[.2]*6))
