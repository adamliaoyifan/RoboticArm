# Shared native contact support in production placement

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-CONTACT-SUPPORT-INTEGRATION
- owner: eng/codex/gpt-6
- generation: 1
- base_revision: 7ff68fa1ee701ed5027fa837241fee8d7a8c2973
- depends_on: S2-NATIVE-SURFACE-ORIGIN

## Scope and decision

Implement the contact-layer definition reviewed in SUPPORT_CONTACT_REVIEW_REPORT.md,
not a larger5cm band or tilted-box permission. Horizontal box bottom only; nominal
empty-box centre projection must lie in convex hull of clipped contact patches.
Only native upper faces equal to requested bottom within existing numerical1e-9m
count; this epsilon is arithmetic, not sensor error. Lower ledges remain obstacles,
never support. Require existing min_support_ratio0.6 with exact partial-cell area.
Unknown above floor, higher geometry, hull and same-source full XYZ volume remain
hard checks. Floor existence is geometric prior only, never observed free volume.

Create a cohesive support module independent of solver/ROS and share one instance
between production generation/scoring and SelectedPoseAdmission. Inject it through
solve/generate as a dependency, not a new launch knob or a v4 route. Direct legacy
offline solver/structural path retains its explicitly documented old rule; it is
not a production entry. Both ComputePlacement invocations and prepare already use
placement_query; runtime uses SelectedPoseAdmission. Preserve candidate order,
headings, motion/Atlas/map/perception/margins and release unchanged.

Use native cell prefix integrals/layer cache to avoid scanning a full footprint
per candidate. A contact area>half a centrally symmetric rectangular footprint
implies centre in its convex hull (separating-line argument); lower configured
thresholds require explicit clipped-patch hull check. The default0.6 is unchanged.
Retire height-band span as a physical tilt proxy on production; resolvable ramps
with insufficient same-level support refuse. Subvoxel slope is not_evaluated.
Diagnostics state contact model, exact area, centre qualification and limits.

## Acceptance and procedure

Pinned production/run.sh Python, no live sim in this unit. One deterministic
source and installed invocation at final source hash; failed attempts retained at
fresh suffixes before repair. Same frozen full-model job follows as another task.

Matrix:1/2cm x4 directed headings x10 contact cases (>=80 units): flat, one lower
cell, bounded hole with sufficient support, broad lower ledge insufficient, sparse
corners, unsupported target height, resolvable ramp, higher occupied cell, unknown,
all unknown. Expected contact areas independently hand-computed or compared with
preserved offline clipped-patch prototype. Add partial edge areas, non-centred
support polygon at configured<0.5, empty centre pixel with surrounding support,
full same-source volume unknown/occupied, floor-prior unknown volume, and common
query/selected-target agreement at an admitted generated pose. All declared
combinations>=1 sample; zero sample=not_evaluated. Require0fail/0skip. AND is
constructed conformance, not a production per-unit success-rate claim.

Retain native-origin matrix; request/runtime and existing shared-query diagnostics
regressions pass with explicit changed expectations only for the new contact
semantics. Legacy direct solver tests must preserve prior behavior. Exact command:
scripts/production/run.sh /usr/bin/python3 scripts/production/test_source.py -q
with new contact matrix, native-origin, selected pose/diagnostics, placement query,
edge, prior requests and settled runtime diagnostics. Include direct solver and
structural tests selected by current package index; expected behavior, not source
spelling. Record actual duration and candidate count on original-size map, without
claiming speedup or imposing unmeasured production threshold.

Reconstruct original34 retained O leases/6versions xpredicted/actual geometry=12,
validate original raw hashes; compare new public predicate and offline reviewed
contact rule, record old refusal and source origins. Must not force real-map pass
if actual evidence disagrees. Source/installed replay and case results equal.
No native trajectory/collision success inferred from map replay.

Commit only owned files and nearest normative docs; production build38 all12,
check_install allpass, installed product imports verified, no source overrides.
Final source hashes must match build receipt/concurrent_changes[]. Keep unrelated
dirty files. Report/role note/agent completion required, parent goal stays active.

## Evidence

contact_support_integration/ under current20261114 evidence; save before revision,
source/dirty/plan hashes, exact finite JSON grids/poses/volume and all failed outputs,
T2<=8MiB per case, total256MiB; original CDRs referenced with verified hashes.
Capture complete/replay_possible fields and missing items explicit. No sim/scored
budget consumed. Historic+5.32mm coverage issue unchanged. Next full-model O,
triggered active-view, G/O and compact deepest-first policy remain separate work.
