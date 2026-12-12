"""Four-update PPO smoke with a process boundary after the second update."""

from pathlib import Path

from safetensors.torch import load, save
import torch

from packing_ml.contract import contract, decode, digest, encode, read_file, tensors
from packing_ml.training.environment import Worlds, task, validate_config
from packing_ml.training.policy import PPO, WindowPolicy, update


def checkpoint(out, policy, optimizer, worlds, metrics):
    state = optimizer.state_dict()
    weights = dict(policy.state_dict(), rng=torch.get_rng_state())
    for index, values in state["state"].items():
        for name, tensor in values.items():
            weights[f"adam.{index}.{name}"] = tensor
    payload = save(weights)
    states = [dict(snapshot=world["snapshot"], window=world["window"]) for world in worlds.states]
    record = dict(config=worlds.config, optimizer=state["param_groups"], states=states, metrics=metrics,
                  seed=17, ppo=PPO, steps=256 * len(metrics), weights_sha256=digest(payload))
    (out / "checkpoint.safetensors").write_bytes(payload)
    (out / "checkpoint.json").write_bytes(encode(record))


def restore(path, policy, optimizer):
    record = decode(read_file(path, 8 << 20))
    payload = read_file(path.with_suffix(".safetensors"))
    if (record["weights_sha256"] != digest(payload) or record["seed"] != 17
            or record["ppo"] != PPO or record["steps"] != 512
            or [m["update"] for m in record["metrics"]] != [1, 2]):
        raise ValueError("invalid update-2 checkpoint")
    data = load(payload)
    torch.set_rng_state(data.pop("rng"))
    state = {}
    for key in list(data):
        if key.startswith("adam."):
            _, i, name = key.split(".")
            state.setdefault(int(i), {})[name] = data.pop(key)
    policy.load_state_dict(data)
    optimizer.load_state_dict(dict(state=state, param_groups=record["optimizer"]))
    return record


@torch.no_grad()
def calibration(config, exchange, policy, out):
    windows = []
    for case in config["calibration"]:
        state = exchange("reset", 0, case=case["case"], seed=case["seed"])
        window = state["window"]
        if sum(window["valid"]) < 2:
            raise ValueError("insufficient eligible calibration positions")
        features, mask = tensors([window], "cpu")
        scores, _ = policy(dict(features=features, mask=mask))
        reference = [s if keep else None for s, keep in zip(scores[0].tolist(), window["valid"])]
        windows.append(dict(window, scores=reference))
    source = dict(model="P11-control" if config["mode"] == "control" else "P11", seed=17,
                  method="placement-ppo-v1", training_sha256=digest(encode(config)), windows=1024)
    schema = dict(**contract(config["geometry"], "candidate-mlp-v1"), source=source)
    vectors = encode(dict(**schema, windows=windows))
    weights = {k: v.tolist() for k, v in policy.actor.state_dict().items()}
    (out / "vectors.json").write_bytes(vectors)
    (out / "training.json").write_bytes(encode(dict(**schema, weight=weights, vectors_sha256=digest(vectors))))


def run(config: dict, out: Path, resume_from=None):
    validate_config(config)
    torch.manual_seed(17)
    policy = WindowPolicy()
    optimizer = torch.optim.Adam(policy.parameters(), lr=.001)
    previous = restore(resume_from, policy, optimizer) if resume_from else None
    metrics = previous["metrics"] if previous else []
    out.mkdir(parents=True, exist_ok=False)
    with task(config, out) as exchange, (out / "transitions.jsonl").open("xb") as trace:
        worlds = Worlds(config, exchange, trace, previous)
        for number in (range(3, 5) if previous else range(1, 3)):
            metrics.append(update(policy, optimizer, worlds, number))
        checkpoint(out, policy, optimizer, worlds, metrics)
        if previous:
            calibration(config, exchange, policy, out)
    return dict(mode=config["mode"], updates=metrics, checkpoint=str(out / "checkpoint.json"),
                physics_steps=sum(m["physics_steps"] for m in metrics))


def train(config: Path, out: Path):
    return run(decode(read_file(config)), out)


def resume(checkpoint: Path, out: Path | None = None):
    config = decode(read_file(checkpoint, 8 << 20))["config"]
    return run(config, out or checkpoint.parent / "resumed", checkpoint)
