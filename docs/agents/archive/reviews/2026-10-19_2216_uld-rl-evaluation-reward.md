# 2026-10-19 -- ULD RL evaluation and reward proposal

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Current evaluation reports mean placed count and geometric volume utilization,
with per-episode termination reasons; it is not a packing-quality acceptance
campaign. Current reward is incremental utilization minus failed-placement cost,
with disabled-by-default potential-based roughness shaping. Fixed current box
volume cannot discriminate successful placements immediately; future returns do.

Recommend reporting final count and utilization separately on identical fixed
arrival sequences, against random-valid and low/deep geometric baselines using
the identical candidate generator. Default workload of 20 boxes may end by supply
exhaustion before capacity: add a separately labelled capacity workload with
ample supply, and never label candidate exhaustion as proven physical fullness.
Keep geometrical safety as hard acceptance constraints, height roughness as a
diagnostic before adding shaping. Hull-valid support-neighbor masking is needed
before interpreting the current unmasked roughness formula on sloped ULD bounds.

Proposed reward alternatives: delta count for a count objective, delta occupied
volume / actual ULD volume for volume objective. Do not choose arbitrary mixed
weights before fixing business priority. Optional shaping is gamma*Phi(next)-Phi,
with zero terminal potential and correct truncation bootstrap. Roughness alone
does not prove future packing or arm reachability. Proposed proxy for later work:
fit rate over a fixed representative box library; this is geometric, not motion.

No implementation changes, new training or performance claims in this discussion.
Suggested future campaign: fixed disjoint validation/test manifests, paired
baselines, multiple training seeds, mean/tail metrics and paired uncertainty;
numeric product improvement threshold remains unapproved.

## Pointers

- research/step-bpp-topk/topk/packing_rl/trainer.py
- research/step-bpp-topk/topk/packing_rl/reward.py
- research/step-bpp-topk/cfg/packing_rl/uld.yaml
- docs/status/evidence/uld_rl_initial/SUMMARY.md
- https://people.eecs.berkeley.edu/~russell/papers/icml99-shaping.pdf
