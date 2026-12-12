# N2 geometry throughput

Run after the N2 parity and replay checks in [the runtime guide](README.md).
Use the installed external interpreter. Set `REFERENCE` to the directory
containing Humble's `input.json`, and `PB` to a fresh evidence directory.

```bash
env -u PYTHONPATH -u PYTHONHOME "$VENV/bin/python" -I -m packing_newton.benchmark \
    --input "$REFERENCE" --out "$PB"
```

This compares nominal voxel checks on identical arrays. Each trial is a
fresh process. It verifies the reference manifest, loads the data, warms
up once, checks every repetition against the reference and writes the last
verified decision matrix. The timed numerator is 16 × 1280 groups × 8
candidates. The denominator runs from input validation to persisted decisions.
The separate warm query rate includes scheduling, GPU row-ID transfers,
device synchronization and returned decisions. It excludes initialization,
checks and disk I/O. Complete policy replay including sorting is timed in
the Humble receipt. Neither rate estimates three-box episodes per hour.

CPU trials use 1, 4, 8, 16 and 32 processes with one native math thread.
GPU trials use 1, 8, 32, 64 and 128 live groups per call. The 40 tuning
groups repeat in order 32 times so all widths see full batches without
touching scored cases. Pick the highest median throughput in three trials
per width, resolving ties toward smaller widths. Then alternate five
fresh CPU and GPU trials on the 1280 scored groups.

`summary.json` retains both rates, timings, group sizes, process peaks,
affinity and fingerprints. Each trial also retains its log, host load
samples and decisions. A mismatch stops the run with the divergent arrays.
The command exits successfully only if both five-run ranges are at most
30% of their medians and median GPU throughput is at least 1.5 times CPU.
Retain the CPU path when that gate fails.
