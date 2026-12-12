"""Public single-box features and their packing order."""

import json
import math
import re
from hashlib import sha256
from pathlib import Path

import torch


DEPLOY_GEOMETRY = "840466fe16b9036931302613f59a72d604e1f279cd13c15fdb1426b0b8673b74"
COLUMNS = ["x_container_m", "y_container_m", "z_container_m", "swapped_xy"]
MAX_POSITIONS = 4096
VARIANTS = {"WA": (17, -1), "WB": (29, 1)}


def contract(geometry: str, architecture: str = "linear-v1") -> dict:
    if not isinstance(geometry, str) or not re.fullmatch("[0-9a-f]{64}", geometry):
        raise ValueError("invalid geometry hash")
    if architecture not in {"linear-v1", "candidate-mlp-v1"}:
        raise ValueError("model architecture mismatch")
    return dict(geometry=geometry, architecture=architecture, features="position-v1",
                columns=COLUMNS, normalization="identity-v1", dtype="float32")


def encode(data) -> bytes:
    return json.dumps(data, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()


def digest(data: bytes) -> str:
    return sha256(data).hexdigest()


def read_file(path: Path, limit: int = 1 << 20) -> bytes:
    if not path.is_file() or path.is_symlink():
        raise ValueError(f"expected a regular local file: {path}")
    with path.open("rb") as stream:
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError(f"oversize file: {path}")
    return data


def unique_fields(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON key")
        result[key] = value
    return result


def decode(data: bytes) -> dict:
    parsed = json.loads(data.decode("utf-8"), object_pairs_hook=unique_fields)
    if not isinstance(parsed, dict):
        raise ValueError("expected JSON object")
    return parsed


def finite(number) -> bool:
    return type(number) in (int, float) and math.isfinite(number)


def public_row(observation: dict) -> tuple[list, bool]:
    """Select only public settled poses. Padding and unknown support stay masked."""
    if observation["present"] is False or observation["support_known"] is False:
        return [0., 0., 0., 0.], False
    if observation["present"] is not True or observation["support_known"] is not True:
        raise ValueError("expected boolean observation masks")
    x, y, z = observation["center_container_m"]
    swapped = {"wdh": 0, "dwh": 1}[observation["orientation"]]
    return [x, y, z, swapped], True


def tensors(windows: list[dict], device: str) -> tuple[torch.Tensor, torch.Tensor]:
    """Validate a rectangular batch before any float32 conversion."""
    width = len(windows[0]["ids"])
    if not 1 <= width <= MAX_POSITIONS:
        raise ValueError("empty or oversize window")
    for window in windows:
        ids, rows, mask = window["ids"], window["features"], window["valid"]
        if not all(type(x) is list and len(x) == width for x in (ids, rows, mask)):
            raise ValueError("invalid window shape")
        if not all(isinstance(i, str) and 0 < len(i) <= 256 for i in ids) or len(set(ids)) != width:
            raise ValueError("invalid or duplicate position ID")
        if not all(type(v) is bool for v in mask) or not any(mask):
            raise ValueError("invalid or empty mask")
        for row in rows:
            if not isinstance(row, list) or len(row) != len(COLUMNS) or not all(map(finite, row)):
                raise ValueError("expected four finite numeric features")
            if row[3] not in (0, 1):
                raise ValueError("invalid orientation")
    features = torch.tensor([w["features"] for w in windows], device=device, dtype=torch.float32)
    valid = torch.tensor([w["valid"] for w in windows], device=device, dtype=torch.bool)
    if not features.isfinite().all():
        raise ValueError("features overflow float32")
    return features, valid
