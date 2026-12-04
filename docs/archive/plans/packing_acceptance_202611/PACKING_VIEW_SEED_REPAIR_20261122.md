# Startup camera IK seed continuity repair

Owner eng/codex/gpt-6; parent PACKING-SEARCH-20261119; subtask
ADMISSION-ROOT-REPAIR, generation 2; base
`d65d2e57385a6bc4a59f18f0d9c1dc143e2626b9`; dependencies none. This is the next
engineering generation within the original eight-hour user authorization,
ending no later than 2026-11-22T07:55:05+08:00. It does not renew prior budgets
or certify generation 1 resource compliance.

## Evidence and causal boundary

The static follow-up under
`docs/status/evidence/packing_admission_repair/20261122/observation_followup/`
found no retained valid measured finite prefix crossing the 453 unknown voxels
of one nominal-valid release enclosure. At one archived aperture frame,
371 voxels lie behind nearer measured returns. Own-robot geometry predicts
230 occluded voxel centres at that measured configuration. This is not a claim
that every occluder is the robot or that unretained historical frames were empty.

A frozen eight-seed pure-IK comparison at the same camera target found the
archived request seed refines to a different physical branch, with zero
own-robot-occluded centres versus 202 at the refined historical branch. These
are predicted robot visibility counts, not measured free space. Four native
private-scene requests qualified positive/explicit-collision controls and
certified both routes against the archived full scene and original unknown
interior guard. The alternative used 191 direct-check samples. Native
connector equivalence to historical MoveGroup is not claimed. Measured
horizontal foreground and physical floor-hit classification remain open.

## Implementation

1. Extend the existing runtime-model-bound `StartupViewJointModel` with one
   deterministic camera-target seed refinement from the immutable measured
   named joint state. Reuse the existing offline FK/IK solver and actual URDF
   limits; do not add another planner, robot state owner, model or view pool.
2. Feed this refinement only as the seed of the existing single native
   collision-aware GetPositionIK call. Preserve the original measured seed for
   the final limit-legal winding selection. An IK seed grants no motion authority.
3. On ordinary nonconvergence, retain the original measured seed and record
   the result explicitly. Malformed input, damaged model/target or invalid
   claimed solver output refuses. Validate finite values, bounded revolute
   joints, target frame and independent FK residuals before using a hint.
4. Charge local refinement to the existing ten-second IK allowance, pass only
   the remaining duration to the native request, and refuse before RPC if
   exhausted. Keep native IK count one, existing view/action count unchanged,
   whole-arm unknown-interior guard and existing MoveGroup refusal semantics.
5. Save measured seed/refined hint, solver result/FK errors, target/model
   identity and stage durations at the existing startup boundary. Update nearby
   documentation and the recurring-repair skill: a legal camera pose, FOV and
   winding do not establish useful unobstructed rays.

No runtime code reads this experiment's 453-voxel fixture, G11 joint vector,
container simulation mesh or future box information. Visibility is not used to
clear cells. No margins, support thresholds, release gaps, unknown handling,
view counts or packing candidate ranking change. Environmental occlusion may
remain even when the robot branch improves; no full-cycle outcome is promised.

## Verification and evidence

- Unit and actual driver-goal controls exercise reachable seed refinement,
  nonconvergence, independently invalid solver output, reordered/malformed
  named joints, invalid target/model/limits, deadline exhaustion, immutable
  measured seed during asynchronous updates, and guard path refusal. Each
  independent deterministic case runs once; require zero fail/error/skip.
  This finite AND matrix is functional coverage, not a reliability estimate.
- Use the real robot's generated kinematic model for a source-bound regression
  of the archived camera target: refined seed must be within limits and have
  position/orientation residuals at most 1e-6 m/rad. These are numerical IK
  convergence tolerances, not new physical safety margins.
- Preserve the completed four native requests, seven ray controls with winding
  and translation checks, exact CDRs, qualified mesh identity and failures.
  Reuse their evidence only if the underlying model/solver/connector bytes
  remain unchanged; otherwise mark reuse inapplicable before running anything.
- Run focused startup observation/joint/driver tests, not the unrelated full
  native acquisition suite or another admission-domain sweep. Rebuild the
  affected production install and run existing installed-byte/import checks;
  all applicable checks must pass, with concurrent source changes reported.
- Additional work is bounded by the original deadline: no new map writes,
  acquisitions, admission-domain scans, scored cases or physical motion; no
  more native requests are required by this implementation plan. Focused
  behavioral tests and one build/install verification suffice unless a new
  failure requires a preserved correction.

Retain all files under the new follow-up directory, with report, machine
summary, command/program/input hashes, failures, scoped verification and
outstanding physical input requirements. Do not alter the sealed engineering
bundle. Commit only owned source/docs/evidence. A scoped implementation pass
does not close the physical floor-source dependency, g10/g11 connection live
coverage, original3 or capacity work. No new live task is dispatched here.
