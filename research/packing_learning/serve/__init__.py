"""Private, sequential, length-bounded JSON Lines over the parent's pipes."""

import sys
from pathlib import Path

import torch

from packing_ml.contract import decode, encode, tensors
from packing_ml.export import Ranker, load_model


MAX_PACKET_BYTES = 1 << 20
REQUEST_FIELDS = {"type", "request_id", "window", "ids", "features", "valid"}


def rank(model: Ranker, request: dict) -> dict:
    if set(request) != REQUEST_FIELDS or request["type"] != "rank":
        raise ValueError("invalid request schema")
    for field in ("window", "request_id"):
        value = request[field]
        if not isinstance(value, str) or not 1 <= len(value) <= 256:
            raise ValueError(f"invalid {field}")
    features, valid = tensors([request], model.receipt["device"])
    if not all(request["valid"]):
        raise ValueError("send only eligible positions")
    scores = model.scores(features, valid)
    if not scores.isfinite().all():
        raise ValueError("nonfinite score")
    return dict(type="scores", request_id=request["request_id"], window=request["window"],
                ids=request["ids"], scores=scores[0].tolist())


def send(message: dict):
    data = encode(message) + b"\n"
    if len(data) > MAX_PACKET_BYTES:
        raise ValueError("oversize response")
    sys.stdout.buffer.write(data)
    sys.stdout.buffer.flush()


@torch.inference_mode()
def serve(weights: Path, geometry: str, device: str) -> None:
    model = load_model(weights, geometry, device)
    rank(model, dict(type="rank", request_id="probe", window="probe", ids=["probe"],
                     features=[[0., 0., .65, 0]], valid=[True]))
    send(dict(type="ready", receipt=model.receipt))
    while data := sys.stdin.buffer.readline(MAX_PACKET_BYTES + 1):
        if len(data) > MAX_PACKET_BYTES or not data.endswith(b"\n"):
            raise ValueError("oversize or truncated request")
        send(rank(model, decode(data)))
