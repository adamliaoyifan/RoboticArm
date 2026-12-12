"""Synthetic W wiring fixtures. No physical-task assets or observations."""

import random
from pathlib import Path

import torch

from packing_ml.contract import VARIANTS, contract, digest, encode, public_row, tensors




def windows(holdout: bool) -> list[dict]:
    rng = random.Random(827 if holdout else 281)
    result = []
    for i in range(16 if holdout else 64):
        # Keep both ends visible. The mask exercises missing support and padding.
        columns = list(range(8))
        rng.shuffle(columns)
        shift = (i % 4 + 1) * 0.011 if holdout else 0.
        mirror = -1 if holdout and i % 2 else 1
        rows, mask = [], []
        for column in columns:
            x = mirror * ((column - 3.5) * .14 + rng.uniform(-.02, .02)) + shift
            row, valid = public_row(dict(
                center_container_m=[x, rng.uniform(-.65, .35), .65 + .24 * rng.randrange(4)],
                orientation=rng.choice(("wdh", "dwh")),
                present=column != 3 or i % 3 != 0,
                support_known=column != 2 or i % 2 == 0))
            rows.append(row)
            mask.append(valid)
        result.append(dict(ids=[f"w{i}-{j}" for j in range(8)], features=rows, valid=mask))
    return result


def train(model: str, geometry: str, out: Path) -> dict:
    schema = contract(geometry)
    seed, direction = VARIANTS[model]
    torch.manual_seed(seed)
    training = windows(False)
    features, valid = tensors(training, "cpu")
    # Signed x labels induce the specified strict order. Fit all four columns.
    target = direction * features[..., 0]
    layer = torch.nn.Linear(features.size(-1), 1, bias=False)
    initial = layer.weight.detach().clone()
    for step in range(180):
        error = layer(features).squeeze(-1) - target
        loss = error[valid].square().mean()
        if step == 0:
            initial_loss = loss.item()
        layer.zero_grad()
        loss.backward()
        with torch.no_grad():
            layer.weight.sub_(.45 * layer.weight.grad)
    if torch.equal(initial, layer.weight) or not loss.item() < initial_loss:
        raise ValueError("training failed to reduce loss")

    held_out = windows(True)
    x, mask = tensors(held_out, "cpu")
    with torch.inference_mode():
        predictions = layer(x).squeeze(-1)
    for window, scores, keep, rows in zip(held_out, predictions, mask, x):
        valid_rows = [j for j, ok in enumerate(keep) if ok]
        predicted = sorted(valid_rows, key=lambda j: -scores[j].item())
        expected = sorted(valid_rows, key=lambda j: -direction * rows[j, 0].item())
        if expected != predicted:
            raise ValueError("incorrect held-out rank")
        window["scores"] = [s.item() if ok else None for s, ok in zip(scores, keep)]
    provenance = dict(model=model, seed=seed, training_sha256=digest(encode(training)),
                      method="W-masked-sgd-v1", windows=len(training))
    vectors = encode(dict(**schema, source=provenance, windows=held_out))
    source = dict(**schema, source=provenance, weight=layer.weight.detach().tolist(),
                  vectors_sha256=digest(vectors))
    out.mkdir(parents=True, exist_ok=False)
    (out / "training.json").write_bytes(encode(source))
    (out / "vectors.json").write_bytes(vectors)
    (out / "inputs.json").write_bytes(encode(training))
    return dict(**provenance, initial_loss=initial_loss, final_loss=loss.item(),
                initial_weight=initial.tolist(), weight=source["weight"], held_out=len(held_out))
