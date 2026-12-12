"""Compare all valid scores against training-process outputs."""

from pathlib import Path
from statistics import median
from time import perf_counter

import torch

from packing_ml.contract import contract, decode, digest, finite, read_file, tensors
from packing_ml.export import load_model


def check(weights: Path, vectors: Path, geometry: str, device: str, benchmark: bool) -> dict:
    with torch.inference_mode():
        model = load_model(weights, geometry, device)
        data = read_file(vectors)
        if digest(data) != model.receipt["vectors_sha256"]:
            raise ValueError("reference digest mismatch")
        reference = decode(data)
        windows = reference.pop("windows")
        if reference != dict(**contract(geometry, model.receipt["architecture"]), source=model.receipt["source"]) or len(windows) != 16:
            raise ValueError("reference schema or count mismatch")
        predictions = []
        for window in windows:
            x, valid = tensors([window], device)
            predictions.append(model.scores(x, valid)[0].tolist())
        report = dict(receipt=model.receipt, comparisons=[])
        for window, scores in zip(windows, predictions):
            report["comparisons"].append(compare(window, scores))
        if benchmark and model.receipt["architecture"] != "linear-v1":
            raise ValueError("the W benchmark requires linear-v1")
        if benchmark:
            report["benchmark"] = measure(vectors.with_name("training.json"), windows, model, device)
        return report


def compare(window, scores):
    active = [i for i, v in enumerate(window["valid"]) if v]
    expected = window["scores"]
    if len(expected) != len(scores) or any(
            not finite(expected[i]) or not finite(scores[i]) for i in active):
        raise ValueError("invalid reference or prediction")
    errors = [abs(expected[i] - scores[i]) for i in active]
    best = max(active, key=scores.__getitem__)
    if max(errors) > 1e-5 or best != max(active, key=expected.__getitem__):
        raise ValueError("score or top position mismatch")
    return dict(first=window["ids"][best], max_abs_error=max(errors), errors=errors,
                scores=[score if ok else None for score, ok in zip(scores, window["valid"])])


def measure(source: Path, windows: list[dict], model, device: str) -> dict:
    training = read_file(source)
    if digest(training) != model.receipt["source_sha256"]:
        raise ValueError("training source digest mismatch")
    original = torch.nn.Linear(4, 1, bias=False, device=device)
    original.weight.copy_(torch.tensor(decode(training)["weight"], device=device))
    batch = tensors(windows * 2, "cpu")
    expected = torch.tensor([[s or 0. for s in w["scores"]] for w in windows] * 2)
    if batch[0].shape != (32, 8, 4):
        raise ValueError("benchmark requires 32 x 8 windows")

    def run(infer):
        if device == "cuda":
            torch.cuda.synchronize()
        start = perf_counter()
        values = infer(batch[0].to(device), batch[1].to(device)).cpu()
        if device == "cuda":
            torch.cuda.synchronize()
        elapsed = (perf_counter() - start) * 1e3
        if not torch.allclose(values, expected, atol=1e-5, rtol=0):
            raise ValueError("benchmark inference mismatch")
        return elapsed

    predictors = dict(training=lambda x, valid: original(x).squeeze(-1).masked_fill(~valid, 0.),
                      release=model.scores)
    for predict in predictors.values():
        run(predict)
    rounds = {k: [] for k in predictors}
    for _ in range(5):
        for key, predict in predictors.items():
            samples = [run(predict) for _ in range(100)]
            rounds[key].append(dict(samples_ms=samples, p95_ms=sorted(samples)[94]))
    medians = {k: median(r["p95_ms"] for r in results) for k, results in rounds.items()}
    peak = torch.cuda.max_memory_reserved() if device == "cuda" else None
    return dict(rounds=rounds, median_p95_ms=medians, cuda_peak_reserved_bytes=peak,
                passed=medians["release"] <= 50 and (peak is None or peak <= 4 * 1024**3))
