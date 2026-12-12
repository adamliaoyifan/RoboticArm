"""Release and load small FP32 position rankers without executable checkpoints."""

import re
from dataclasses import dataclass
from pathlib import Path

import torch
from safetensors.torch import load, save

from packing_ml.contract import COLUMNS, VARIANTS, contract, decode, digest, encode, finite, read_file


def validate_source(source: dict) -> None:
    if not isinstance(source, dict) or set(source) != {
            "model", "seed", "training_sha256", "method", "windows"}:
        raise ValueError("invalid training source")
    if (source["model"] not in VARIANTS or source["seed"] != VARIANTS[source["model"]][0]
            or source["method"] != "W-masked-sgd-v1" or source["windows"] != 64):
        raise ValueError("unsupported training source")
    if not isinstance(source["training_sha256"], str) or not re.fullmatch(
            "[0-9a-f]{64}", source["training_sha256"]):
        raise ValueError("invalid training digest")


def validate_weight(weight: torch.Tensor) -> None:
    if weight.shape != (1, len(COLUMNS)) or weight.dtype != torch.float32:
        raise ValueError("invalid weight shape or dtype")
    if not weight.isfinite().all():
        raise ValueError("nonfinite weight")


def export(source: Path, out: Path) -> dict:
    artifact = read_file(source)
    record = decode(artifact)
    weight = record.pop("weight")
    if (not isinstance(weight, list) or len(weight) != 1 or not isinstance(weight[0], list)
            or not all(map(finite, weight[0]))):
        raise ValueError("invalid source weight")
    matrix = torch.tensor(weight, dtype=torch.float32)
    validate_weight(matrix)
    vectors = read_file(source.with_name("vectors.json"))
    provenance = record["source"]
    validate_source(provenance)
    if record != dict(**contract(record["geometry"]), source=provenance, vectors_sha256=digest(vectors)):
        raise ValueError("source schema or reference digest mismatch")
    reference = decode(vectors)
    windows = reference.pop("windows")
    if len(windows) != 16 or reference != dict(**contract(record["geometry"]), source=provenance):
        raise ValueError("reference schema mismatch")
    metadata = dict(**record, source_sha256=digest(artifact))
    data = save({"weight": matrix}, metadata={"contract_sha256": digest(encode(metadata))})
    manifest = dict(**metadata, weights_sha256=digest(data))
    out.mkdir(parents=True, exist_ok=False)
    (out / "model.safetensors").write_bytes(data)
    (out / "model.json").write_bytes(encode(manifest))
    (out / "vectors.json").write_bytes(vectors)
    return dict(**manifest, manifest_sha256=digest(encode(manifest)))


@dataclass(frozen=True)
class Ranker:
    weight: torch.Tensor
    receipt: dict

    def scores(self, features, valid):
        raw = torch.nn.functional.linear(features, self.weight).squeeze(-1)
        return raw.masked_fill(~valid, 0.)


def load_model(path: Path, geometry: str, device: str) -> Ranker:
    if path.name != "model.safetensors" or not path.is_absolute() or path.resolve() != path:
        raise ValueError("expected canonical absolute model.safetensors path")
    weights = read_file(path, 16384)
    manifest = read_file(path.with_name("model.json"), 16384)
    record = decode(manifest)
    if record.pop("weights_sha256") != digest(weights):
        raise ValueError("weights digest mismatch")
    validate_source(record["source"])
    expected = dict(**contract(geometry), source=record["source"],
                    source_sha256=record["source_sha256"], vectors_sha256=record["vectors_sha256"])
    if record != expected:
        raise ValueError("model schema or geometry mismatch")
    # Bind the manifest to the same in-memory bytes passed to safetensors.
    size = int.from_bytes(weights[:8], "little")
    header = decode(weights[8:8+size])
    if header.get("__metadata__") != {"contract_sha256": digest(encode(record))}:
        raise ValueError("embedded contract digest mismatch")
    state = load(weights)
    if set(state) != {"weight"}:
        raise ValueError("invalid weight keys")
    validate_weight(state["weight"])
    receipt = dict(**record, weights_sha256=digest(weights), manifest_sha256=digest(manifest),
                   device=device, inference="packing-ml/1", torch=torch.__version__)
    return Ranker(state["weight"].to(device), receipt)
