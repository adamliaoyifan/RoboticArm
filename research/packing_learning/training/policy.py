"""The sibling placement actor and PPO update, restricted to the PE-v1 window."""

from types import SimpleNamespace
from time import perf_counter

from isaaclab.utils.buffers import CircularBuffer
from topk.packing_rl import ppo
from topk.packing_rl.policy import PlacementActorCritic
import torch
from torch import nn
from torch.distributions import Categorical


PPO = dict(clip=.2, grad_clip=.5, epochs=2, minibatch_size=64, value_coef=.5, entropy_coef=.01)
STEPS, WORLDS = 32, 8


class WindowPolicy(nn.Module):
    observation_keys = ("features", "mask")
    evaluate_actions = PlacementActorCritic.evaluate_actions

    def __init__(self):
        super().__init__()
        original = PlacementActorCritic(hidden=64)
        self.actor = original.actor
        self.actor[0] = nn.Linear(4, 64)
        self.critic = original.critic

    def forward(self, batch):
        features, mask = batch["features"], batch["mask"]
        if not mask.any(-1).all():
            raise ValueError("empty action mask")
        hidden = self.actor[1](self.actor[0](features))
        scores = self.actor[2](hidden).squeeze(-1).masked_fill(~mask, -torch.inf)
        context = hidden.masked_fill(~mask.unsqueeze(-1), 0.).sum(1) / mask.sum(1, keepdim=True)
        return scores, self.critic(context).squeeze(-1)


@torch.no_grad()
def collect(policy, worlds, offset):
    history = CircularBuffer(max_len=STEPS, batch_size=WORLDS, device="cpu")
    features, masks = [], []
    physics_steps = 0
    for tick in range(STEPS):
        x, mask = worlds.batch()
        scores, value = policy(dict(features=x, mask=mask))
        dist = Categorical(logits=scores)
        actions = dist.sample()
        transitions, (next_x, next_mask) = worlds.step(actions.tolist(), offset + tick)
        _, next_value = policy(dict(features=next_x, mask=next_mask))
        rewards = torch.tensor([t["reward"] for t in transitions], dtype=torch.float32)
        terminated = torch.tensor([t["terminated"] for t in transitions])
        truncated = torch.tensor([t["truncated"] for t in transitions])
        history.append(torch.stack((actions, dist.log_prob(actions), value, next_value,
                                    rewards, terminated, truncated), -1))
        features.append(x)
        masks.append(mask)
        physics_steps += sum(t["physics_steps"] for t in transitions)
    actions, old_logp, values, following, rewards, done, timeout = history.buffer.transpose(0, 1).unbind(-1)
    advantages, returns = ppo.generalized_advantage(
        rewards, values, following, done.bool(), timeout.bool(), gamma=.99, lam=.95)
    # Window widths can change across ticks. Padding cannot become a selectable action.
    x = nn.utils.rnn.pad_sequence([row for group in features for row in group], batch_first=True)
    mask = nn.utils.rnn.pad_sequence([row for group in masks for row in group], batch_first=True)
    data = dict(features=x, mask=mask, actions=actions.long().flatten(), old_logp=old_logp.flatten(),
                advantages=advantages.flatten(), returns=returns.flatten())
    if not mask.gather(1, data["actions"][:, None]).all():
        raise ValueError("rollout contains invalid actions")
    return data, dict(physics_steps=physics_steps, terminated=int(done.sum()), truncated=int(timeout.sum()))


def update(policy, optimizer, worlds, number):
    start = perf_counter()
    data, counts = collect(policy, worlds, (number - 1) * STEPS)
    sampled = perf_counter()
    before = policy.actor[0].weight.detach().clone()
    metrics = ppo.optimize(policy, optimizer, data, SimpleNamespace(ppo=SimpleNamespace(**PPO)))
    delta = (before - policy.actor[0].weight.detach()).abs().max().item()
    if metrics["grad_norm"] <= 0 or not delta > 0:
        raise ValueError("missing gradient or unchanged actor")
    elapsed = perf_counter() - start
    return dict(update=number, samples=data["actions"].numel(), elapsed_s=elapsed,
                sampling_s=sampled - start, update_s=elapsed - (sampled-start),
                actor_max_delta=delta, **counts, **metrics)
