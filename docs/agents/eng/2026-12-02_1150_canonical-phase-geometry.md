# 2026-12-02 -- Canonical cargo geometry implementation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: CANONICAL-GEOMETRY-20261202
- subtask: IMPLEMENT
- base_revision: cf0122efcf8045b2035cfc20f509dc68ced69e74
- started_at: 2026-12-02T10:24:59+08:00
- completed_at: n/a

## Summary

Candidate support/actual-layer reservation committed at 964a6204 and b602f23b.
Phase authority, O-owned model constraints, exact geometry consumption and
conservative settled qualification committed at b9c766bc. Frozen replay tools
and provenance checks committed at41fb5789. Frozen six-cell comparison at
df7642da completed; later lost-ack reconciliation at9727dea5 and reporting at
1ad29d8a passed installed controls. Final report commit b303aec6. No production
default changed and no simulation launched. Full acceptance remains blocked.

## Requirement

User-approved nine-hour plan, KR1-6, deadline19:24:59+08:00. Same physical
box/phase/version must have one collision authority. No post-top extra views.
Original3 and separate natural stacking2 remain hard live gates. A missing
spatial calibration must preserve the prior bound, never invent confidence.

## Changed

- `build/agent-worktrees/canonical-phase-geometry-20261202/src/luggage_planning/`
- `build/agent-worktrees/canonical-phase-geometry-20261202/src/luggage_mapping/`
- `build/agent-worktrees/canonical-phase-geometry-20261202/src/uld_occ_observer/`
- `build/agent-worktrees/canonical-phase-geometry-20261202/src/luggage_description/`
- `build/agent-worktrees/canonical-phase-geometry-20261202/src/luggage_packing/`

## Verification

- Candidate focused pytest command and environments in `candidates09.log`:34 passed (development imports).
- Cargo/map/runtime pytest invocation and result in `settled_python02.log`:374 passed (development imports).
- `colcon ... --packages-select uld_occ_observer` in `observer_ros_build01.log`:built new interfaces; this precedes latest raw-provenance/proof-CAS additions and is not final install acceptance.
- `scripts/production/canonical_geometry_replay.py --runtime .../search_budget_campaign/20261201/live_runs/campaign02/runtime --execution 6727683907326055_af95c86715ab7570 --output .../old_free_development01`:4032/4032 original sensor-free ROI probes change from allowed to occupied using recorded actual attachment/final world geometry. No new trajectory or settled qualification claim.
- Native Release rerun with newly declared behavior fixtures:15/15 pass,96.23s (`observer_ctest03.log`); old S0 historical judge remains not_evaluated because its archived manifests are absent. Original12/16 failure retained; new fixtures are not historical replay.
- Native MoveIt full/diff round trip preserves cargo authority/version and fixed collision verdicts (`native_scene01.log`). Packed CellValue remains at most8 bytes;29 native cargo controls pass.
- Historical227 binding ledger closes;18 upper bindings correspond to6 exact positions, all receive reserved credits in the declared controlled grant scenario (`candidate_credit01.json`). Not a motion feasibility claim.
- Derived three-case input authorities frozen SHA25626860b22d299ce5202274b285171a63932f3d5c34c49cc3319f3541a7221f6ec; cargo counts0/1/2. Three mutation controls pass.
- Latest focused additions36/36 pass (`canonical_python06.log`), earlier affected suite375/375 (`settled_python03.log`). These are development checks.
- Official clean build launched at41fb5789, receipt `build01/manifest.json`; no source mutation while building.

### Final installed and experiment evidence

- Scored build03=df7642da; six cells (three fixtures x batched/canonical x seed0),
  all6 PLAN_READY with complete native six-leg certificates. Raw CDR identities
  independently checked in `raw_campaign_verification01.json`.
- Preparation pairs24.169/26.220,27.122/37.909,259.397/510.903 seconds (old/new).
  Median27.122→37.909s (+39.77%); no speedup. Installed layout comparator yields
  equal/better/better for canonical, with original preference bands retained.
- Original227 admissions reproduce exactly. All18 original accepted upper
  bindings now collide with retained bound; independent FCL nominal0/18 versus
  retained18/18. Nominal gap12.8567mm versus retained overlap16.9795mm. These
  primitives are not settled physical truth. Scheduling cannot bypass this.
- Lost MoveIt reply after successful apply reproduced against build03:
  `ack_loss_control01`1 failed,3 passed. Focused reconciliation fix and negative
  shape/version/metadata/epoch controls pass9/9; final affected installed set
  `required_behavior10`555 passed,245 installed product modules,0 source imports.
- Build04 at1ad29d8a17 packages10.59s, unchanged inputs;365 installation checks
  pass. Only build dirty entry was scored-install archive, now moved under
  ignored build/frozen-installations with inventory/relocation receipts.
- Three optional legacy compatibility failures independently reproduce on the
  original baseline (`baseline_compat01`); not represented as passes. Initial
  harness and readiness failures remain preserved, including missing native CLI
  environment in required_behavior09; corrected explicit CLI passes555.
- All18 recorded native processes exited. No Gazebo or execution started.

## Result

Blocked acceptance, not achieved optimization. KR1/3/4/5 have scoped installed,
native and historical controls; KR2 has no real qualified spatial calibration,
and KR6 original3/natural-stack2 were not run. Available94,812,438,528bytes
(~88.3GiB) is below148GiB. The9h limit was not exhausted; absent prerequisites
prevent valid live work. No history deleted, no external process or compression
work disturbed. Natural-stack fixture/live acceptance remain outstanding.

## Pointers

- `docs/agents/discuss/2026-12-02_1028_canonical-phase-geometry.md`
- `docs/status/evidence/canonical_geometry/20261202/approved_plan.md`
- `docs/status/evidence/canonical_geometry/20261202/old_free_development01/result.json`
- `build/agent-worktrees/canonical-phase-geometry-20261202/docs/plans/CANONICAL_PHASE_GEOMETRY_20261202.md`
- `build/agent-worktrees/canonical-phase-geometry-20261202/docs/status/CANONICAL_PHASE_GEOMETRY_20261202.md`
- `docs/status/evidence/canonical_geometry/20261202/preparation_analysis01.json`
- `docs/status/evidence/canonical_geometry/20261202/handoff_state01.json`
