# 2026-11-27 — Seed0 completed-prefix geometry and selection comparison

- role: reviews
- agent: codex-prefilter-impl
- model: gpt-6
- cli: codex
- status: done

## Summary

Captured new/G7 seed0 driver, launch and three execution manifests per run.
Reused frozen completed-digest Prepare/Execute binding and geometry helpers;
all 375 retained Execute check copies agree with their six completed Prepare
plans. Compared only the first three completed boxes, with an explicit captured
cycle cutoff before response decoding. No later CDR, future sequence, full
metrics, simulator reference, native call or online-policy feedback.

New nearest-neighbor nominal gaps decrease for each box, but pair 1–3 increases
172.855→313.649 mm, so the layout is not uniformly tighter. Grounded nominal
footprint utilization is 26.365876% G7 / 26.310289% new. New boxes 1/3 keep their
first certificate; box 2 changes twice with rectangle unchanged, opening count
slightly smaller and planned motion duration shorter. Distinguished ownerless
OCC side-gap scores from computed completed-box nominal distances, and declared
G7's absent certificate-selection trace unknown. No capacity attribution.

Two runs produce identical JSON/PNG; inspected the plot. Preserved 409 input
hashes, four frozen interpretation-source hashes, interval controls and a
reproducible script. Frozen products, contract and engineering tools unchanged.

## Pointers

- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_prefix/README.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_prefix/seed0_prefix.png`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_prefix/seed0_prefix.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_prefix/verification.json`
- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
