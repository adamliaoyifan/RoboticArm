# 2026-10-22 -- Last complete packing revision audit

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only Git/worktree and preserved-evidence audit. The latest demonstrated
successful two-box scored packing run is `gate3_aprime_r5`, started
`2026-10-19T17:26:15+08:00`, runtime HEAD
`7377959a9b6e282ba281c434b55455e24c18402f`. Its verdict was recorded by
`1c22ceee`. The manifest records two dirty entries; the verdict describes
these as runtime-generated files, so this is not an assertion of a pristine
checkout. The suite reports attempted=2, packed=2, termination=MAX_BOXES,
goto failures=0, wall=277.9 seconds. Verify XY errors were 36.5 and
0.0115 mm against the unchanged 40 mm bar. This proves the bounded two-box
chain, not a full-container capacity result: capacity_claim_valid=false.

Inspected all 37 immediate-child suite/manifest pairs in the G3 run root.
The only other suite with packed>=2 is multi_run04 (2/3, planning budget
exhausted), which is not complete. Subsequent r6 records 1/2 DYNAMIC_BODY;
r7 records 0/1 PLACE_PLAN_transit; r8/r9 abort before useful execution;
r10/r11 record 0/1 HANDOFF_SETTLE_TIMEOUT. No later successful full-chain
run was found in these records. A separate prior-branch unscored two-box
success at clean dede7125 on October 17 predates r5.

At inspection, primary master HEAD was `599c96a8`, with 40 status entries.
Its common ancestor with r5 is `b1de4cb9`; master has seven unique commits,
all documentation/plans, while r5 has 116 unique commits. The committed
master delta since the common ancestor is eight documentation files only.
The dirty source/config/model/atlas changes are additional to HEAD and are
not covered by the r5 evidence.

Current integration is branch `agent/eng/integration-prior-g1` in
`/tmp/elfin-master-pack-baseline-g3`, HEAD `0b670dc8`, two untracked entries
(`pydeps-frozen`, `scripts/g3/transit_diag_run.sh`). It descends from r5 by
160 commits, 507 files, 58,870 insertions and 440 deletions including docs
and evidence. Product/scripts/contracts account for 268 files, 28,248
insertions and 440 deletions. Prior source tip is `f3209f3f` in
`/tmp/elfin-placement-prior-g1`, clean, integrated by `8af46ad4`.

Material integration changes relative to r5 include release dwell, local
collision recess, release pose/contact capture, kinematic-release/follow
grace (`ce361117`), prior pickup/placement preparation and pack hooks,
shared occupancy-corridor/staging route generation, spline derivative
time scaling, and execution wait using the minimum of certified and G3
budgets. Mapper snapshot services were added/serialized, but depth-view
mutation is explicitly parked pending OccupancyMapStore integration.
Recent commits add bounded trajectory/joint-command diagnostics and a
vendored instrumented gz_ros2_control plugin. These are source-established
differences, not a causal attribution of the observed settle failures.
No build, test, simulator, or hardware run was performed for this audit.

## Pointers

- `docs/status/evidence/master_pack_recovery/2026-10-14_g3/gate3_aprime_r5/manifest.json`
- `docs/status/evidence/master_pack_recovery/2026-10-14_g3/gate3_aprime_r5/suite.json`
- `/tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/VERDICT.md`
- `/tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/VERDICT_r7.md`
- `/tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/VERDICT_r8_r11.md`
- `docs/agents/reviews/2026-10-20_1026_prior-g3-merge-scope-audit.md`
- `docs/agents/eng/2026-10-17_0638_current-two-box-regression.md`
- `7377959a9b6e282ba281c434b55455e24c18402f`, `1c22ceee`, `599c96a8`, `0b670dc8`
