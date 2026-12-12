"""Bridge the P09 private task port to the eight-world learner."""

from contextlib import contextmanager
import os
from pathlib import Path
import select
import subprocess

from packing_ml.contract import contract, decode, digest, encode, finite, tensors


def validate_config(config: dict):
    contract(config["geometry"])
    if config["mode"] not in ("p09", "control"):
        raise ValueError("unsupported training mode")
    seen = set(config["reserved_families"])
    if not seen:
        raise ValueError("missing Q and site family exclusions")
    for split, seeds in (("train", range(100, 108)), ("calibration", range(200, 216))):
        if len(config[split]) != len(seeds):
            raise ValueError("incomplete split")
        for item, seed in zip(config[split], seeds):
            if item["seed"] != seed or item["case"] != f"{split}-{seed}":
                raise ValueError("unexpected case identity")
            family = item["family"]
            if not family or family in seen:
                raise ValueError("duplicate layout family")
            seen.add(family)


@contextmanager
def task(config: dict, out: Path):
    if config["mode"] == "control":
        from packing_ml.fixtures.train import Control
        yield Control()
        return
    binary = Path(os.environ["PACKING_NEWTON_BIN"])
    root = Path(config["root"])
    if not binary.is_absolute() or binary.name != "packing-newton" or not root.is_absolute():
        raise ValueError("expected absolute Newton command and case root")
    args = [str(binary), "task", "--root", str(root), "--out", str(out / "newton")]
    with (out / "task.stderr").open("xb") as err, subprocess.Popen(
            args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err) as process:
        def exchange(op, world, **fields):
            process.stdin.write(encode(dict(op=op, world=world, **fields)) + b"\n")
            process.stdin.flush()
            if not select.select([process.stdout], [], [], 60)[0]:
                raise TimeoutError("task response timeout")
            line = process.stdout.readline(1 << 20)
            if not line.endswith(b"\n"):
                raise ValueError("truncated task response")
            reply = decode(line)
            if "error" in reply:
                raise ValueError(f"task error: {reply['error']}")
            return reply
        try:
            yield exchange
            process.stdin.close()
            if process.wait(timeout=10):
                raise RuntimeError("task shutdown failed")
        finally:
            if process.poll() is None:
                process.kill()


def valid_choice(window, index):
    if not 0 <= index < len(window["ids"]) or window["valid"][index] is not True:
        raise ValueError("invalid action")
    return window["ids"][index]


def validate_step(reply, physical):
    terminated, truncated = reply["terminated"], reply["truncated"]
    if (type(terminated) is not bool or type(truncated) is not bool
            or terminated and truncated or not finite(reply["reward"])):
        raise ValueError("invalid end flags or reward")
    if (terminated or truncated) and not reply.get("final_observation"):
        raise ValueError("missing final observation")
    if physical and (not reply["solver"] or type(reply["physics_steps"]) is not int
                     or reply["physics_steps"] <= 0):
        raise ValueError("no physical step evidence")


class Worlds:
    def __init__(self, config, exchange, log, checkpoint):
        self.config = config
        self.exchange = exchange
        self.log = log
        self.states = []
        for world in range(8):
            if checkpoint is None:
                state = self.reset(world)
            else:
                previous = checkpoint["states"][world]
                state = exchange("restore", world, snapshot=previous["snapshot"])
                if state["window"] != previous["window"]:
                    raise ValueError("restored decision mismatch")
            self.states.append(state)

    def reset(self, world):
        item = self.config["train"][world]
        return self.exchange("reset", world, case=item["case"], seed=item["seed"])

    def batch(self):
        return batch([state["window"] for state in self.states])

    def step(self, indices, tick):
        if len(indices) != 8:
            raise ValueError("incomplete action table")
        choices = [valid_choice(state["window"], i) for state, i in zip(self.states, indices)]
        transitions, next_windows = [], []
        for world, choice in enumerate(choices):
            state = self.states[world]
            reply = self.exchange("step", world, id=choice)
            self.log.write(encode(dict(tick=tick, world=world, window=digest(encode(state["window"])),
                                       action=choice, response=reply)) + b"\n")
            self.log.flush()
            validate_step(reply, self.config["mode"] == "p09")
            done = reply["terminated"] or reply["truncated"]
            self.states[world] = self.reset(world) if done else reply
            # A timeout bootstraps its final observation. Terminations bootstrap zero in GAE.
            next_windows.append(reply["final_observation"] if reply["truncated"]
                                else self.states[world]["window"])
            transitions.append(reply)
        return transitions, batch(next_windows)


def batch(windows):
    width = max(len(window["ids"]) for window in windows)
    padded = []
    for window in windows:
        count = width - len(window["ids"])
        padded.append(dict(ids=window["ids"] + [f"padding-{i}" for i in range(count)],
                           features=window["features"] + [[0.] * 4] * count,
                           valid=window["valid"] + [False] * count))
    return tensors(padded, "cpu")
