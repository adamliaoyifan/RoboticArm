# Measured stationary-box association, same-region gain and durable aliases

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-CONTINUATION-CORE
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: cfd74904bf78780a331a10c95f01ab90ad685553
- depends_on: S2-VIEW-INPUTS-INTEGRATION

## Scope

Implement the measured continuation core consumed later by the existing O owner
and orchestration, not a parallel motion route. No sensing/margin/support change.
Do not conflate this unit with later actual-joint original-target reprepare,
default-cycle dispatch or full-model triggered recovery. Preserve run11 functional
pass and its physical coverage issue. Optional recovery cannot gate healthy plans.

## Frozen algorithm boundary

A ROS-free association policy has no production default: caller supplies named
metre depth residual, RGB channel L2 difference (0..sqrt(3)*255), pixel bbox margin,
minimum paired points/fraction, bounded sample count and nonempty provenance.
Experimental values qualify only constructed conformance, not hardware accuracy.

Require exact before/after domain/view bindings, matching contact model/world
frame, explicit stationary premise, and after acquisition strictly later than the
actual settle stamp (which is after original acquisition). IDs/generations may
change; they are never proof. Unproject original positive finite raw depth in
its region, restrict to directly observed original domain cells/plane residual,
and deterministically subsample under explicit work bound. Project actual world
points into the new calibrated camera, compare raw depth and actual paired RGB.
Assess every received candidate including duplicate/held entries. Insufficient
global visible evidence is unresolved. Bbox world-overlap below required fraction
is incompatible; enough overlap but missing paired evidence is unresolved;
observed geometric/photometric conflict is incompatible. Exactly one compatible
candidate and no unresolved competitor is required; winner must be selected in
the new acquisition. Record all counts/verdicts and exact source/policy digests.
This is conditional association under the stated policy, not identity certainty.

Compare information on a fixed bilinear sampling lattice over the ORIGINAL world
footprint. Explicit caller grid size, maximum4096targets as resource bound. For
each identical world target compare projected region membership, positive finite
raw depth and depth residual under that same recorded policy. Report gained/lost
samples, never global bitmap growth or invented support. Require unique accepted
association and bindings. Gain does not admit suction: independent new measured
domain/full directed quality and whole-chain checks still required.

Ledger may adopt a new domain only with a typed accepted association from an
already authorized domain, retaining original task/count/limits/open time. Store
proof digest; repeated adoption is nonrenewing. Rename/cross-task alias reuse,
wrong-parent/rejected proof, expiry and clock rollback refuse. Adopt after final
allowed view is permitted within time budget (no new motion); later dispatch
still refuses at original count. Old ledgers migrate lazily without resetting
budgets. Named per-task alias resource cap128 default, explicitly configurable.

## Required finite workload and commands

One constructed trigger per named mechanism, AND conformance, not a per-box
reliability estimate. Missing mandatory sample=not_evaluated, not pass.

Constructed16x16RGB/depth planar scenes with actual camera transforms and a
translated second camera, changed ID/generation. Explicit experimental policy:
0.005m residual,20RGB L2 units,0pixel bbox margin,6points,0.8fraction,256maxsamples;
provenance fixture-only, no hardware claim. Cover unique changed ID; duplicate and
held competitor ambiguity; missing RGB; depth/colour conflict; missing depth;
clipped/out-of-frame; invalid source/model/premise/settle/stamp; selected mismatch;
policy invalidity; immutable/digest binding; no mutation of original evidence.

Region cases: same original footprint gain from missing to measured; unchanged
region despite larger unrelated bitmap gives zero; wrong world region, source
mismatch and refused association cannot qualify; no depth/region permission
fabrication. Retain target-level before/after observations. Budget cases: aliases
across restart, retry without renewal, new task rename refusal, limits unchanged,
wrong parent/rejected proof/cross-task reuse, last-motion adoption, time expiry,
clock rollback, alias capacity and old-file compatibility.

Exact gate through production/run.sh and scripts/production/test_source.py -q:
src/luggage_perception/test/test_stationary_pickup_association.py
src/luggage_planning/test/test_pickup_view_information.py
src/luggage_planning/test/test_pickup_view_budget.py
src/luggage_planning/test/test_pickup_view_budget_aliases.py
plus existing input/evidence/service/history/quality and observation/proposal
regressions named in preflight. Record any opt-in/history skips separately.

No source edits during tests. Commit code+nearest architecture+focused tests,
complete production build/check_install, then close only this core subtask.
A later owner service/whole-chain native and full-model recovery witness is required.

## Dump matrix

|Boundary|Captured unit/trigger|Budget/inspection|
|---|---|---|
|association|each fixture;before/after full RGB/depth/domain/view,policy,settle,all verdicts|64MiB;npz/JSON fixture replay|
|same region|each fixture;fixed original world targets and paired measured flags|32MiB;target JSON|
|ledger|each fixture;before/after durable JSON,proof and deterministic clocks|16MiB;focused behavioral assertions|
|environment/source|pre/post hashes,dirty diff,commands,junit,source archive|128MiB;gate manifest|

Total256MiB per numbered gate; preserve failed attempts, no overwrite. Every
triggered failed boundary must have raw replay data before repeat. Capture-health
checks verify all declared artifacts/hashes and mandatory sample keys. No Gazebo
needed for this unit, no hardware calibration constants or performance claims.
