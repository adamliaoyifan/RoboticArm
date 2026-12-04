# 2026-10-19 -- Buffered batch placement training design

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Designed v2 batch placement with bounded buffer and autonomous visible-item
selection, following the user's explicit clarification. Final volume utilization
is the primary objective: successful volume delta reward, gamma=1, zero reward
for defer/reject, no count/flatness/holding penalty. Current arrival plus B waiting
slots; defer advances arrivals, each item deferred at most once, every batch
terminates in at most 2N valid decisions. Described STEP-inspired masked
Transformer actor-critic/PPO, versioned action/observation contracts, scheduler
ownership, checkpoints, module changes and engineering/quality evaluation gates.

This is a design artifact, not implemented functionality or a long-training launch.
Buffer capacity 4 and training hyperparameters are proposed configurable defaults.
User chose bounded buffer/autonomous selection and corrected objective to volume.

## Pointers

- research/step-bpp-topk/docs/topk/ULD_BATCH_POLICY_PIPELINE.md
- research/step-bpp-topk/models/transformer_model.py
- research/step-bpp-topk/policy/masked_moppo.py
- research/step-bpp-topk/topk/packing_rl/env.py
