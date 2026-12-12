# N3 fixed-duration release benchmark

After the [functional checks](README.md), run the installed wheel against
the same C2 handoff. Choose a new directory for `PB` in the evidence tree.
Use a fixed CUDA and Warp cache, a single visible GPU and one native math
thread. Keep the physics parameters unchanged throughout.

```bash
env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
    "$V/bin/python" -I -m packing_newton.physics.throughput \
    --manifest "$C2_LIVE/input.json" --out "$PB"
```

Here `V` is the isolated virtual environment from the functional checks.
The input covers 4 layouts × 2 order IDs × 32 seeds. Each world receives
the specified fixture body and one prescribed first release. A and B select
the two F3 actions and key the independent x and y release errors in every
layout. The error is the first two SHA-256 bytes of
`layout/order/seed/1`, each modulo 11 minus 5 millimetres. Policy actions,
subsequent arrivals and robot trajectories are outside this measurement.

Three tuning rounds use only seeds 32–35, repeated four times in order
to fill the widest batch. Pick the highest median parallel rate among
8, 32, 64 and 128, resolving ties toward the smaller width. Alternate five
single-world and five chosen-width trials with seeds 0–31. Every trial runs
in a fresh process. Each process reuses models for the same ordered topology
and restores every world at the release boundary.

Throughput counts 1,200 steps per world, including failed placements. The
clock starts at input validation and ends after saving the traces and verdicts.
The report separates initialization, device stepping, transfers and scoring
with persistence. It samples GPU memory and host load, and records the Warp
pool high water mark. The CPU has no matching Newton solver in this probe.

Each trial retains per-world poses, velocities, contacts and classifications.
Any divergence in contact classes, outcome, supporter or next-target status,
a final displacement above 1 mm or a rotation difference above 0.1° stops
the comparison. Tune and score references are independent. A pass requires
five paired trials, both relative ranges ≤ 30%, median throughput ratio ≥ 2
and peak process and pool usage ≤ 28 GiB. Missing samples or a noisy series
leave the rate unassessed. Use `summary.json` for the verdict and each
trial's `worlds.jsonl` and numbered NPZ files for replay.
