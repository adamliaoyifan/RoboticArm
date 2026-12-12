"""Release and load small FP32 position rankers without executable checkpoints."""

import re
from dataclasses import dataclass
from pathlib import Path

import torch
from safetensors.torch import load, save

from packing_ml.contract import COLUMNS, VARIANTS, contract, decode, digest, encode, finite, read_file


def validate_source(source: dict, architecture: str) -> None:
    if not isinstance(source, dict) or set(source) != {
            "model", "seed", "training_sha256", "method", "windows"}:
        raise ValueError("invalid training source")
    if architecture == "candidate-mlp-v1":
        if (source["model"] not in ("P11", "P11-control") or source["seed"] != 17
                or source["method"] != "placement-ppo-v1" or source["windows"] != 1024):
            raise ValueError("unsupported PPO source")
    elif (source["model"] not in VARIANTS or source["seed"] != VARIANTS[source["model"]][0]
            or source["method"] != "W-masked-sgd-v1" or source["windows"] != 64):
        raise ValueError("unsupported training source")
    if not isinstance(source["training_sha256"], str) or not re.fullmatch(
            "[0-9a-f]{64}", source["training_sha256"]):
        raise ValueError("invalid training digest")


def validate_weight(state: dict, architecture: str) -> None:
    if architecture == "candidate-mlp-v1":
        shapes = {"0.weight": (64, 4), "0.bias": (64,), "2.weight": (1, 64), "2.bias": (1,)}
        if set(state) != set(shapes) or any(
                p.dtype != torch.float32 or p.shape != shapes[k] or not p.isfinite().all()
                for k, p in state.items()):
            raise ValueError("invalid candidate model weights")
        return
    if set(state) != {"weight"}:
        raise ValueError("invalid weight keys")
    weight = state["weight"]
    if weight.shape != (1, len(COLUMNS)) or weight.dtype != torch.float32:
        raise ValueError("invalid weight shape or dtype")
    if not weight.isfinite().all():
        raise ValueError("nonfinite weight")


def export(source: Path, out: Path) -> dict:
    artifact = read_file(source)
    record = decode(artifact)
    weight = record.pop("weight")
    architecture = record["architecture"]
    if architecture == "candidate-mlp-v1":
        if not isinstance(weight, dict):
            raise ValueError("invalid actor state")
        state = {k: torch.tensor(v, dtype=torch.float32) for k, v in weight.items()}
    elif (not isinstance(weight, list) or len(weight) != 1 or not isinstance(weight[0], list)
            or not all(map(finite, weight[0]))):
        raise ValueError("invalid source weight")
    else:
        state = {"weight": torch.tensor(weight, dtype=torch.float32)}
    validate_weight(state, architecture)
    vectors = read_file(source.with_name("vectors.json"))
    provenance = record["source"]
    validate_source(provenance, architecture)
    if record != dict(**contract(record["geometry"], architecture), source=provenance, vectors_sha256=digest(vectors)):
        raise ValueError("source schema or reference digest mismatch")
    reference = decode(vectors)
    windows = reference.pop("windows")
    if len(windows) != 16 or reference != dict(**contract(record["geometry"], architecture), source=provenance):
        raise ValueError("reference schema mismatch")
    metadata = dict(**record, source_sha256=digest(artifact))
    data = save(state, metadata={"contract_sha256": digest(encode(metadata))})
    manifest = dict(**metadata, weights_sha256=digest(data))
    out.mkdir(parents=True, exist_ok=False)
    (out / "model.safetensors").write_bytes(data)
    (out / "model.json").write_bytes(encode(manifest))
    (out / "vectors.json").write_bytes(vectors)
    return dict(**manifest, manifest_sha256=digest(encode(manifest)))


@dataclass(frozen=True)
class Ranker:
    weight: torch.Tensor | dict
    receipt: dict

    def scores(self, features, valid):
        linear = torch.nn.functional.linear
        if isinstance(self.weight, dict):
            hidden = linear(features, self.weight["0.weight"], self.weight["0.bias"]).relu()
            raw = linear(hidden, self.weight["2.weight"], self.weight["2.bias"]).squeeze(-1)
        else:
            raw = linear(features, self.weight).squeeze(-1)
        return raw.masked_fill(~valid, 0.)


def load_model(path: Path, geometry: str, device: str) -> Ranker:
    if path.name != "model.safetensors" or not path.is_absolute() or path.resolve() != path:
        raise ValueError("expected canonical absolute model.safetensors path")
    weights = read_file(path, 16384)
    manifest = read_file(path.with_name("model.json"), 16384)
    record = decode(manifest)
    if record.pop("weights_sha256") != digest(weights):
        raise ValueError("weights digest mismatch")
    validate_source(record["source"], record["architecture"])
    expected = dict(**contract(geometry, record["architecture"]), source=record["source"],
                    source_sha256=record["source_sha256"], vectors_sha256=record["vectors_sha256"])
    if record != expected:
        raise ValueError("model schema or geometry mismatch")
    # Bind the manifest to the same in-memory bytes passed to safetensors.
    size = int.from_bytes(weights[:8], "little")
    header = decode(weights[8:8+size])
    if header.get("__metadata__") != {"contract_sha256": digest(encode(record))}:
        raise ValueError("embedded contract digest mismatch")
    state = load(weights)
    validate_weight(state, record["architecture"])
    receipt = dict(**record, weights_sha256=digest(weights), manifest_sha256=digest(manifest),
                   device=device, inference="packing-ml/1", torch=torch.__version__)
    params = {k: v.to(device) for k, v in state.items()}
    return Ranker(params.get("weight", params), receipt)
