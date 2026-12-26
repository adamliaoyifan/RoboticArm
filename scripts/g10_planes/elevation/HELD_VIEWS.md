# S3/S5 controlled support and release observations

These offline fixtures use the S0 container grid and the S1 native observer transport. They grant no field calibration or execution authority. All poses and rectangle bounds are absolute metres in `container_link`. Box dimensions are lengths.

`observe_support(directory, binary, pads=pads)` returns a snapshot, S1 height evidence and the exact frame tuple. Supply one or two disjoint coplanar rectangles as `(instance_id, (x0, y0, x1, y1), top_z_container)`. Three optical captures at 100, 200 and 300 ms use two independent calibrated stations. The exact synthetic extrinsics and clock leave a half-depth-step uncertainty of 0.5 mm. A controlled tag identifies each measured pad return. The private snapshot withdraws declared free space below measured occupied columns. Raw native states and sources are retained at `0/`.

`observe_placed(released, planned, wdh, initial=snapshot, frames=frames, pads=pads, binary=binary, release_ns=release_ns, settled_ns=settled_ns, path=path)` uses the actual release pose to settle the box on the physical pads. Independent footprint clipping checks contact with each pad, 60% minimum total area and centre inclusion. S2 separately checks load and stability. The S0 ceiling camera intersects the settled body and the visible pads. The planned target is supplied only to adoption and the two same-pose queries. The observer replays the initial three frames, checks the reconstructed source and pages, and integrates both fresh 30 Hz exposures in the same post-settle window. Three prior free updates give log odds `3 log(0.4/0.6)`. Where all three passed through the new top, one hit at `log(0.7/0.3)` still leaves negative log odds. The `one_frame` control records that refusal.

Full native requests and replies are in `replay/{0,1}/`. Post-release the private view expires all remaining declared free cells and previous measured free evidence occluded by new hits. All occupied measurements survive. The original surface, volume and observed revision remain available in the native export. The S0-style `result.json` records full D2 coverage, acquisition stamps, physical contact and explicit next-query overlap. Missing, stale and hidden observations carry no success or retry permission.

## Verification

From a clean checkout with the unchanged S0 Release underlay, run the focused tests with a new evidence directory. The tests build the existing S1 observation transport once.

```bash
source "$HOME/ADAM/g7-held-placement/scripts/setup/env.sh"
export PYTHONPATH="$PWD/scripts:$PWD/src/luggage_description:$PWD/src/luggage_packing:$PWD/src/luggage_mapping:$PWD/src/luggage_planning:$PYTHONPATH"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export HELD_VIEWS_OUT="$HOME/RoboticArm-master/docs/status/evidence/g7-prescan/held-views-$(date +%Y%m%d-%H%M%S)"
nice -n 15 /usr/bin/python3 -B -m pytest -p no:cacheprovider -q --tb=short scripts/g10_planes/elevation/test_held_views.py
```

The two controls use standard WDH at (0.18, −0.12, 0.40) and carryon DWH at (0.20, −0.12, 0.385). Both use a 50 mm release gap above the nominal 260 mm bottom and physically land at 259.75 mm. Each must match every target column, reject a second overlapping placement, preserve occupied hits and remove all remaining declarations. The two-pad case also requires direct fresh returns across the entire 80 mm gap. The first-frame, early-frame, occlusion, missing pad and incomplete-source controls must fail closed.

## One additional R08 exposure

`held_increment.start_increment(directory, binary, pads=pads)` returns the initial observation and a single-use `resume` function. The R08 fixture uses `(('A', (-.20, -.46, .56, .22), .25975),)`. A fixed 2 × 2 pixel dropout in the second exposure leaves grid cell (39, 24) with two left observations. All eight centred R08 directions need this cell. The missing right view can be recovered at 400 ms. `resume()` captures the full right image, including the first right returns in that column. `resume('unrelated')` sees only the far corner. Both return the same snapshot, evidence and frame tuple format as `observe_support`.

The provider records the request before acquisition. It replays the three original frames, checks native pages and receipts against the frozen inputs, then uses the fourth integrated frame. A second request raises `INCREMENT_ALREADY_CONSUMED`. The controlled replay is independent of wrist motion and field calibration. To run both controls with the environment above, set a fresh `HELD_INCREMENT_OUT` and run `nice -n 15 /usr/bin/python3 -B -m pytest -p no:cacheprovider -q scripts/g10_planes/elevation/test_held_increment.py`.
