# G10 read-only planning rehearsal

## Why

Check whether measured box height can select a conservative private world and still yield a fully certified two-arrival plan on an admissible fixture. Keep the field switch absent. The native placement gate and execution ports retain their existing policy.

## Run

Use a clean Humble Release build containing the full stack and free localhost domains 169 and 171. From the integration checkout run the following commands. Set G6_PARENT_ROOT to a separate clean build of HEAD^ for rollback.

```bash
export G6_PARENT_ROOT=/path/to/parent
out=$(mktemp -d)
for phase in unit live perf rollback
do
  bash scripts/g10_planes/f05c/verify.sh --phase "$phase" --parent "$(git rev-parse HEAD^)" --out "$out/$phase" || break
done
```

For development only, G6_UNDERLAY selects a compatible workspace containing the native binaries. Build luggage_mapping and luggage_packing in the candidate and overlay candidate planning sources. This mode allows dirty worktrees and records their status. It cannot establish release performance.

- Unit runs the G5 integration tests, DDS, the earlier regression suite and the new geometry and cache tests.
- Live runs the original three native probes, then the same two arrivals with native and envelope worlds. The synthetic detector takes rendered RGBD and mask messages. Directed fixture slots use y = −0.38 m then y = 0 m. Both scans use 25 mm ray pitch. The second measurement raycasts the returned settled pose. The test checks refreshed instance, generation, map and plan, equal start joints, six legs, certification, issuance and rejection of altered messages.
- Recheck matches the certificate by hashing its archived request and response. It submits the same samples with native voxel objects, preserving phase-specific attachments. A high return above the pickup leaves the original path free. The envelope closes 24 cells under it. The same path must then fail with COLLISION. ValidateRouteV2 echoes caller digests, so the caller checks a deliberately wrong digest.
- Perf repeats five native and five envelope pairs. The summary CSV contains inclusive stage times. The counter covers only instrumented preparation boundaries. This script alone does not certify independent parent timing, site hardware or physical support.
- Rollback runs the original bridge in the parent workspace.

After freezing F03B masks, separately run the held-out scorer. The four masks and six subsets must all have observations and agree with the independent archived reference within 0.001 mm.

```bash
python3 scripts/g10_planes/f05c/holdout.py "$masks" "$lidar_dir" "$splits_json" "$out/holdout.json"
```

Keep failed run directories intact. The preparation subdirectory contains both arrival CDRs, traces, grid receipts and compressed endpoint boundaries. Rescore captures with `python3 scripts/g10_planes/f05c/audit.py "$out/perf" 5` before a summary exists. Use a new output path for every run.
