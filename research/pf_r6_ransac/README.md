# PF-R6-RANSAC-RESEARCH (isolated, ROS-free prototypes)

Research comparison of support-plane estimators for PF-R6, per
`docs/plans/pf_r6_support_plane_method_research.md` at plan revision
`14c23038d0bdc0e211588d65cfb40c1cce7869a2`. Nothing here edits
production PF-R6 files; the committed production estimators are snapshotted
read-only into `luggage_perception/` (see `PROVENANCE.md`).

## Comparators (`pfr6bench/methods.py`)

| key | what it is |
|---|---|
| `baseline_ransac` | verbatim committed 3-point minimal-sample RANSAC (200 fixed iterations, highest-supported-plane preference) |
| `zmode_median` | dominant-z-bin cluster + median (fail-closed robust z estimator from the PF-R6 handoff "Proposed Direction") |
| `one_point_constrained_ransac` | horizontal-prior 1-point RANSAC + classical confidence-based early stopping (nearest constrained-RANSAC candidate; *not* claimed to be the recalled automotive method) |
| `grid_seed_robust_z` | per-cell lowest-point seeds + robust-z over seeds (Himmelsbach-2008/Axelsson-2000 lineage adaptation) |

Every comparator is a drop-in replacement for the committed
`_ransac_horizontal_plane` and is run *inside* the unchanged committed
`estimate_local_support` (band, annulus, side coverage, reason codes), so
identical non-privileged candidate sets and identical fail-closed semantics
are guaranteed by construction (`pfr6bench/harness.py`).

## Run the offline comparison

Run the prototype tests from the workspace root. Put the research directory
first so the comparator uses the frozen estimator snapshot identified in
[PROVENANCE.md](PROVENANCE.md).

```bash
source scripts/setup/env.sh
PYTHONPATH="$PWD/research/pf_r6_ransac:$PYTHONPATH" /usr/bin/python3 \
    -m pytest -q research/pf_r6_ransac/tests/test_prototypes.py
PYTHONPATH="$PWD/research/pf_r6_ransac:$PYTHONPATH" /usr/bin/python3 \
    research/pf_r6_ransac/pfr6bench/bench.py \
    --out "$EVIDENCE_DIR" --raw-dir "$RAW_DIR"
```

## Score a preserved Gate 8 capture

Use the directory that contains `capture_rows.json` and the matching NPZ
files. The offline benchmark reads these inputs without a simulator.

- `capture_rows.json` contains a JSON array. Each usable row has a `trial`,
  a frame ID (`fid`) and a `top` object with `center_xy`, `top_z`, `yaw`,
  `width`, and `depth`. Positions and dimensions are in metres. Yaw is in
  radians. The scorer skips rows without a frame ID.
- Each `<fid>.npz` contains `raw_world`, an N × 3 array of world XYZ points
  in metres. These points came from the depth image aligned to the same
  acquisition as the detector's top estimate.
- `gt_box_id` identifies the carryon, standard, or large group.
  `gt_height_m` provides the optional height reference. Only reporting
  uses these fields. Each estimator receives the same points, top estimate,
  and fixed workspace.

```bash
PYTHONPATH="$PWD/research/pf_r6_ransac:$PYTHONPATH" /usr/bin/python3 \
    research/pf_r6_ransac/pfr6bench/bench_offline.py \
    --capture-dir "$CAPTURE_DIR" --out "$EVIDENCE_DIR/sim_gate8.json"
```

The report includes per-frame estimates, support-valid rates by size,
height errors in millimetres, and differences from the baseline. Check
`n_usable_frames` and the size groups before interpreting the result.
The original compact metrics were removed with the evidence tree on
2026-10-23.
