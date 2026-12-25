"""Ordered Unix seqpacket commands and one receipt per completed physical step."""
from contextlib import contextmanager
import json
import socket


# Stay below the Unix socket send buffer. JSON never contains a raw NUL,
# so it can mark a continuation while ordinary packets keep their wire format.
_CHUNK_BYTES = 128 * 1024


@contextmanager
def exclusive_world():
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as guard:
        try:
            guard.bind("\0elfin-simulation-world")
        except OSError as exc:
            raise RuntimeError("simulation slot occupied") from exc
        yield


def send(channel, packet):
    data = json.dumps(packet, allow_nan=False, separators=(",", ":")).encode()
    for start in range(0, len(data), _CHUNK_BYTES):
        end = start + _CHUNK_BYTES
        chunk = data[start:end]
        if end < len(data):
            chunk = b"\0" + chunk
        if channel.send(chunk) != len(chunk):
            raise ConnectionError("partial command")


def receive(channel):
    chunks = []
    while True:
        data, _, flags, _ = channel.recvmsg(262144)
        if not data or flags & socket.MSG_TRUNC:
            raise ConnectionError("missing or truncated receipt")
        if not data.startswith(b"\0"):
            chunks.append(data)
            return json.loads(b"".join(chunks))
        chunks.append(data[1:])


class Session:
    def __init__(self, world, epoch, dt_ns):
        if not world or type(epoch) is not int or epoch <= 0 or dt_ns not in (5000000, 10000000):
            raise ValueError("invalid world identity or physics period")
        self.identity = dict(schema=1, world=world, epoch=epoch, dt_ns=dt_ns)
        self.seq = 0
        self.pickup = None
        self.ready = True

    def packet(self, kind, seq):
        return dict(self.identity, kind=kind, seq=seq, sim_ns=seq * self.identity["dt_ns"])

    def check(self, packet, kind, seq):
        expected = self.packet(kind, seq)
        if not isinstance(packet, dict) or any(
                type(packet.get(k)) is not type(v) or packet[k] != v for k, v in expected.items()):
            raise ValueError("stale or invalid world packet")

    def advance(self, channel, target=None, cycle=None):
        if not self.ready:
            raise RuntimeError("session stopped")
        self.ready = False
        request = self.packet("step", self.seq + 1)
        if target is not None:
            request["target"] = target
        send(channel, request)
        state = receive(channel)
        if cycle is not None and cycle.hold is not None:
            self.check(state, "tool", self.seq + 1)
            send(channel, cycle.sample(state))
            state = receive(channel)
        self.check(state, "state", self.seq + 1)
        self.seq += 1
        self.pickup = state.get("pickup")
        self.ready = True
        return state
