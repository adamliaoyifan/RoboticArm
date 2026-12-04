# Normal observed preparation cycle with bounded pre-pick recovery

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-CYCLE-INTEGRATION
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: dfd62e45396bd22537ea37efa33c1e1de0769b40
- depends_on: S2-VIEW-RUNTIME-CONTINUATION

## Behavior and boundaries

Add a cohesive reusable node-layer recovery workflow under joint_operation and
wire the existing explicit-start single/three-box simulation client to it.
Preserve the initial prepare request/response with exact measured detection/domain
as one PreparationAttempt. Normal success returns unchanged without sensing or
motion. Only SEARCH_INCOMPLETE with owner-issued localized probes matching that
request/domain/contact model may propose an extra view. Other errors never do.

Use an explicit per-task config: motion count,total recovery seconds,existing
camera sampling/optical bounds/work caps,explicit association policy and bounded
information grid. No implicit production count or hardware error tolerance.
Absence or zero count disables views; normal fully observed operations still run.
Log config and resource/provenance separately from physical accuracy.

The same normal operator/physics cycle supplies one stable pickup task key,
preserved across pre-pick preparation retries; create a new key only for a new
externally authorized box cycle. Native runtime ledger remains authoritative.
Release the initial O lease before any extra motion. Use the actual empty view
Action,require successful submitted terminal empty result and settle stamp,
re-arm raw capture, then obtain an exact detection/domain strictly after that
stamp. Call the existing runtime continuation service with the actual receipt.
Unique matching/alias persistence/contact/payload/full planning remain owners'
responsibility; helper cannot fill support or change sealed attachments.

Keep original placement first: after associated continuation with new unresolved
probes, prefer those probes under remaining limits. Do not reuse superseded old
geometry after a verified new acquisition. If no original-target gap remains or
motion count is exhausted but time remains, run normal preparation once on the
latest verified observation, allowing existing candidate order/other decidable
contacts. Its budget is clipped to remaining recovery time; no reset. Pure
IK/service/budget failure alone never creates another observation requirement.
View planning failures try each remaining valid probe at most once; every actual
controller dispatch counts,including failure/cancel. Nonterminal/loaded or
transport-uncertain outcomes stop automatic recovery. Never execute a complete
plan here: normal caller passes a returned plan to existing complete Action.

Update exact observation join to accept optional after_stamp_ns, including
multi-detection exact-domain selection (not always luggage[0]); old default
semantics unchanged. Source time is never replaced with receipt time. Existing
profile and physics/perception/margins/placement policy remain unchanged.

## Frozen acceptance before dispatch

Finite AND mechanism conformance,not per-box reliability. >=1sample per required
mechanism; absent=not_evaluated. Require0unexpected skips/failures and all source
bytes frozen during gate. Exact test list/command/dirty state archived by runner.

Cases:healthy/no-config/zero count;wrong failure or invalid probe gives0view and0
new acquisition; triggered view -> actual-settle/new acquisition -> runtime
continue -> plan uses new detection/domain; original target first; two successive
views keep same task and reduce time; terminal failed dispatch consumes count;
planning-only failure does not but cannot retry same probe forever; ambiguity
keeps old acquisition/probes separate; verified new domain discards old probes;
no gain cannot authorize support; count exhaustion tries ordinary existing-data
fallback while time remains; expiry returns incomplete; no terminal/loaded result
or uncertain transport triggers another motion; fallback budget never renews.

Driver behavior: initial map lease released before view; raw capture rearmed;
one task per box,preserved on plan retry; initial and later acquisitions archive
exact RGB/depth/region service evidence. Startup/readiness without--start emits
no view/reprepare/detection effects. New multi-object/fresh-stamp join cases.

Run focused new workflow/config/driver/join tests plus existing action/runtime/
owner/association/budget/RPC regressions through production/run.sh/test_source.py.
Add actual typed ROS Action/service test for the new workflow using declared
sensor fixtures/scripted actuator/planner boundaries; record scope explicitly.
Build all12packages/check_install and installed module origin+workflow behavior.
Commit only owned files;preserve unrelated foreign dirty/untracked cycle tests.
Full deployment-model triggered recovery and healthy O three-box regression are
next integration gates before closing S2; this unit must not claim them.

## Required failure capture

|Boundary|Input/output|Window/format/replay|Cap|
|---|---|---|---|
|workflow|all config,exact initial/subsequent attempts,probes,task IDs,clocks,action/observation/continuation/fallback calls/results|whole finite case before call/finally;CDR/JSON|64MiB|
|driver and join|exact request/domain/time/map identity/lease release/capture actions,returned plan/error|one case;CDR/JSON scripted ports labelled|32MiB|
|typed transport|actual Action goal/result and service request/response,worker states|one triggered case;CDR/JSON|32MiB|
|revision/profile|source code/config/contracts archive+all-source hashes,dirtypatch,command/env,JUnit,manifest|each numbered gate;tar.gz/JSON/log|128MiB|

Total256MiB/gate. Archive relevant code/config plus exact fixture models; large
unrelated deployment assets retain hashes rather than duplicating them. Require
all raw hashes,required mechanisms and worker teardown. Preserve every failure;
missing replay boundaries require capture repair before another run. No Gazebo
is needed for this finite unit; no physical/performance/hardware claim.
