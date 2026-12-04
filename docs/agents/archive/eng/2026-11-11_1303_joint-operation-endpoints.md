# 2026-11-11 -- Native whole-operation endpoint prerequisite

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-ASSEMBLY
- base_revision: e5d44afc
- started_at: 2026-11-11T12:13:18+08:00

## Summary

Native double-endpoint transport and provenance-bound entry hints now feed the
complete-operation assembler. This prerequisite does not complete the measured
candidate provider, preparation ROS callback or production execution adoption.

## Requirement

Use frozen conservative box geometry once, preserve the nominal measured grasp
at both ends, retain full canonical joint branches/winding, current collision
checks, shared deadline and one in-flight backend query. Hints confer no validity.

## Changed

- Optional up to three entry seeds per endpoint in CheckGraspLocalPaths; hints
  precede generic seeds within the existing total eight attempts. Empty arrays
  preserve legacy ordering. Native malformed rows reject without any witness.
- NativeOperationEndpointPort removes only the explicitly associated pickup box
  in a private scene and passes envelope dimensions and envelope-relative G.
  It preserves other cargo, resets probe payload ACM and retains seed identity.
- OperationCandidate carries immutable typed seed hints; planner passes its
  independent request ID to endpoints and retains refusal reason in its trace.
- Native sampler now copies the actual IK state at the final interpolation
  sample. Preserved failed case showed a second branch join delta near 1e-22;
  exact branch admission correctly refused the prior producer output.

## Verification

193 focused tests passed, zero skipped, including seven real KDL/OMPL/MoveIt
units. Native complete-plan case now uses actual IK endpoint branches rather
than precomputed local branch fixtures; checks original start, full directed
endpoint FK and full six-leg certificate. Out-of-bounds hint is skipped, next
hint provenance is retained; empty hints still work; malformed rows and current
world collision refuse. Actual deployment model/ULD/OCC and physical execution
were not exercised. Generated messages and native local-checker target built.

## Result

Prerequisite committed at `d5a47752`; gate passes. ST-3-ASSEMBLY remains claimed/open; root service and
measured full-footprint candidate/provider integration still required. No
artifact qualification, production success-rate or hardware claim.

## Pointers

- `docs/agents/discuss/2026-11-11_1212_joint-operation-assembly.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/endpoints_04/`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/endpoints_02/native/join_diagnostics.json`
