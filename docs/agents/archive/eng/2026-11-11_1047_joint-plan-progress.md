# 2026-11-11 -- Joint plan stages 0-4 development checkpoint

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

Active user goal is full ST-0..4 implementation, not only a geometry utility.
User clarified that historical deploy_update atlas is not qualified even if
scene hashes match; revalidation/necessary resampling is required before use.
User requests timely clarification and review checkpoints to avoid scope drift.
Checkpoint cadence: baseline audit, joint-plan API decision, first complete
chain verification. Ask before changing target/grasp constraints, motion
behavior, absent-atlas strategy or acceptance; continue independent work.

## Changed

- Native operation endpoints committed at `d5a47752`: 193 focused tests pass,
  zero skipped. Actual KDL pick/place branches, provenance-bound hints, native
  OMPL connections and whole-chain certification run together. Native final
  local sampling preserves exact IK joins after a captured 1e-22 mismatch.
  Root preparation callback and measured full-footprint provider remain open.

- Complete-operation assembly/private phase scenes/native certification prerequisite
  committed at `e5d44afc`: 170 focused tests pass, zero skipped, including real
  MoveIt connections followed by complete controller-sampled collision checking.
  Keeps alternate pick branches, exact winding, explicit release/settled poses
  and verifies actual phase attachment geometry. Native endpoint/provider/service
  adoption and production execution effects remain open; not ST-3/4 completion.

- Native private full-scene connector committed at `46a6d8d7`, real MoveIt/OMPL
  service and Python port tested on an isolated six-joint fixture. Exact joint
  endpoints/winding, current snapshot bytes and actual attachment collision are
  checked; geometric output is untimed and not an operation certificate.
- Qualified structured atlas reader/paired consumer committed at `e1d5b45b`.
  Preserves storage branch indices, actual predecessor transit targets and
  payload metadata; refines exact requested contact and transit and requires
  current carrying checks plus online connection. Production adoption remains.
- User confirmed aligned RGB-D and optional LiDAR are both wrist-mounted and
  selected pre-grasp active views. Decision recorded at `489aedfc`; carrying
  wrist rotation cannot be credited as a new box view. No numeric filling policy
  or inference-only contact admission approved. Observation moves need separate
  unloaded planning; full operation starts from resulting actual q/new evidence.

- Independent complete-plan contract committed at `6c0cd41d`; ROS service schema,
  immutable timed leg/identity/attachment binding, generated CDR adapters.
- Complete-plan pure execution barriers committed at `911e03d4`; no motion before
  live validation, measured actual-attachment suffix validation, released-world
  retreat effect, exact original trajectory reuse and cancellation discipline.
- These bounded units are closed, but native preparation callback, actual MoveIt
  whole-chain planning/certification, effect adapter and driver adoption are not
  implemented. Next native work must not inject predicted geometry into the
  existing confirmed-attachment route entry: it currently requires a provider
  record. The independent plan-only path must keep prediction semantics explicit.
- User API checkpoint approved: add an independent complete-chain preparation
  interface, returning bound pick/place trajectories and event barriers. Preserve
  existing interfaces; revalidate measured attachment before carrying execution.
- Concurrent deployment cleanup now modifies atlas runtime/configuration and
  removes historical scene/atlas files. Do not overwrite that work or qualify
  a transition-state artifact; deployment freeze timing has been asked of user.
- Frozen design/execution plan commit `e7d9a0a1` and claimed ST-0 audit.
- Added reproducible source-first baseline runner that records hashes/import
  paths, exact pytest commands, full logs and immutable run directories.
- Current scene hashes equal historical deploy_update metadata, but URDF/live
  collision qualification remains unverified; artifact explicitly ineligible.
- Pure ST-1 containment unit checks all positive-area intersected raster cells
  of the rotated full footprint plus margin. It does not replace quality/IK
  checks and is not yet adopted by the live evaluator.

## Verification

- Final paired/native/operation focused suite: 131 passed, zero skipped; 12
  paired port boundary traces and real native service request/response CDR kept
  in ST-2-PAIRS/run_06. Paired consumer ports are behavioral doubles, not real
  deployment IK/collision validation; native connector fixture is separately real.
- Broader frame-migration suite remains unavailable in isolated prefixes due to
  luggage_description package resource lookup and retired artifact profiles.
  Failed attempts are retained as incomplete, not rewritten as passing evidence.

- New plan contract/bindings and pure execution suite: 59 passed, zero skipped;
  real generated CDR tested after isolated luggage_msgs build. This demonstrates
  neither native collision validation nor production controller adoption.
- ST-1-DOMAIN strict observed-support prototype and footprint suites: 40
  geometry tests pass, including an observed planar-box positive. Full focused
  regression under ROS Humble: 93 passed, 1 skipped. First unsourced run failed
  one launch-import check (ament_index_python absent), preserved in run_02.
- Sensitivity audit on existing B1 planar fixture (2 mm noise, default 5% depth
  dropout), seeds 0/1/2: each scans 2240 centres and admits zero full 180 mm
  footprints. This is evidence that strict raw observed support is unsuitable
  as an unreviewed replacement for geometric box-face containment. Boundary
  arrays are durable in ST-1-DOMAIN/dropout_01. User was asked to decide bounded
  internal dropout reconstruction versus strict unknown rejection. No live
  adoption until that decision; ST-1-DOMAIN remains open.
- Baseline first attempt: ROS launch_testing plugin imported unrelated duplicate
  test module names. Full failure retained in baseline_01. Pure test runner now
  disables external pytest plugin autoload; launch gates remain separate.
- Baseline_02: 56 passed, 2 failed, 1 skipped. Failures are historical deploy
  atlas/file selection expectations against changed scene metadata, not a
  passing baseline. No old artifacts were rewritten to force a hash match.
- `python3 -m pytest -q src/luggage_perception/test/test_suction_footprint_containment.py`:
  20 passed, zero skips. Source-first environment and JUnit/log in pointers.

## Remaining

- User approved bounded internal dropout reconstruction in principle, then
  explicitly required discussion of its bounds: no target-driven hardcoded
  thresholds and no priors unavailable online. Do not treat that approval as
  approval of any numeric policy or automatic hole filling. Current prototype
  only measures strict observed support; no reconstruction is implemented or
  adopted. A depth dropout is not evidence of physical planar support. An image
  bbox is not an observed box-top outline. Synthetic truth stays in fixtures.
- User approved deferring deploy_update model/scene freeze and resampling until
  concurrent deployment cleanup completes; independent development continues.
- ST-0 native/version/workload capture and baseline discrepancy disposition.
- Live evaluator uses majority mask membership; a conservative whole-cell
  same-face domain must be constructed from the admitted observation before
  connecting the containment kernel. Do not equate its 20 tests with ST-1 done.
- Strict support diagnostics are now committed at `70f8b561`; remaining policy
  discussion concerns bounded inferred support. Source inputs include optional
  exact-stamp instance mask, otherwise bbox. Neither fitted rectangle nor bbox
  may be treated as an observed outline. Live backend remains unverified.
- Directed grasp evaluation/binding, structured atlas consumption and fresh
  qualification, complete joint planning and typed execution integration.
- Existing PlanMotionV2 plans/executes one segment; preplanned entire operation
  needs an explicit plan and execution binding, not independent J6 rewriting.
- No simulation or product execution has run. Do not close goal or ST-0..4.
- Native planning boundary review: existing CheckGraspLocalPaths uses a private
  frozen PlanningScene and returns untimed endpoint paths. Existing
  MoveItEdgeAdapter can apply scenes to shared move_group. The independent
  pre-attachment whole-chain planner must preserve private snapshot isolation;
  do not adopt hypothetical attachment by mutating the live carrying scene or
  forging a confirmed provider record. Reuse private native checks and add
  plan-only connecting/timing/certification under explicit predicted geometry.

## Pointers

- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`
- `docs/agents/discuss/2026-11-11_1035_moveit-joint-st0-baseline.md`
- `docs/agents/discuss/2026-11-11_1042_joint-grasp-containment.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-0/baseline_01/`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-0/baseline_02/`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-CONTAINMENT/run_01/`
