"""Deterministic protocol control. Never supplies a solver or physics step."""

import random


class Control:
    def __init__(self):
        self.snapshots = {}

    def __call__(self, op, world, **args):
        if op == "reset":
            seed, step = args["seed"], 0
        elif op == "restore":
            seed, step = args["snapshot"]
        elif op == "step":
            seed, step = self.snapshots[world]
            reward = self.window(seed, step)["features"][int(args["id"])][0]
            step += 1
        else:
            raise ValueError("unknown control operation")
        self.snapshots[world] = [seed, step]
        window = self.window(seed, step)
        reply = dict(window=window, snapshot=[seed, step])
        if op == "step":
            reply.update(reward=reward, terminated=step == 3, truncated=False,
                         final_observation=window if step == 3 else None,
                         solver=None, physics_steps=0)
        return reply

    @staticmethod
    def window(seed, step):
        rng = random.Random(seed * 10 + step)
        rows = [[rng.uniform(-.5, .5), rng.uniform(-.5, .3), .65, i % 2] for i in range(6 + seed % 3)]
        return dict(ids=[str(i) for i in range(len(rows))], features=rows,
                    valid=[i != step for i in range(len(rows))])
