# G/O measured endpoint semantics — generation 1

Parent LOADING-TOLERANCE-GO-20261113; subtask G-PHYSICAL-SEMANTICS;
owner eng/codex/gpt-6; depends G-PHYSICAL-INGRESS;
base/plan revision65c9a31b3e45505345d0622670c91863c8931d3f.

## Evidence before edits

Freeze an analytical probe at .01/.02/.05m on a 1m cuboid, origin(-1,0,.5),
ordinary returns .005m from rear/side/floor closed faces, plus a central return.
Five fresh acquisitions per case; record hit count and final endpoint state,
source identity and unchanged-source revision. Expected physical contract: every
measured ordinary endpoint inside an active native cell contributes an occupied
update, regardless of distance to a usable-volume face. The currently inherited
G diagonal-band helper is only a hypothesis until these probes establish it.
Additionally record current G physical filtering of short/long/negative-Z LiDAR
returns; compare actual O owner source and a compiled native core probe where
possible. O observer.cpp explicitly accepts finite nonzero LiDAR XYZ without
optical near/far thresholds; RGB-D retains configured optical-Z bounds.

## Repair scope

Align the physical G transaction with measured endpoint semantics: ordinary
active-hull hits retained, calibrated terminals suppress only their own hit,
free rays bounded by original measured endpoints and native active grid. Exclude
own terminal cell from free evidence; hit evidence wins across the acquisition.
No near-wall band may erase ordinary hit evidence. No fabricated wall rays,
rounding, semantic floor crop, absolute sensor-error estimate or fusion retuning.
Legacy semantic and old explicitly conservative helper contracts stay separate;
only the production physical transaction chooses the corrected physical path.
Use a cohesive read-only ray preparation module and thin owner mutation method;
retain native grid, geometry locks, Store/snapshot/lifecycle ownership. Any free
ray budget remains bounded and rotates across intersecting measured rays;
ordinary hits are retained even when free-ray work is bounded.

LiDAR finite/nonzero admission matches O, including short, long and negative-Z
returns; RGB-D alone requires positive configured optical-depth limits. Actual
input configuration must clearly state this modality distinction. Default source
composition remains pending; this repair is a prerequisite for empty init.

## Acceptance

Source and installed finite gates, all AND, no production success-rate or timing
inference: all3resolutions x central/rear/side/floor hits become occupied after5
acquisitions. Calibrated counterpart never forcibly clears its terminal or the
cell behind; an ordinary overlapping hit still wins. Outside-hull endpoint
cannot create a cargo hit, but actual traversed active cells may receive free
updates; missing rays/nonfinite/zero inputs give no free-space evidence. Translated
rotated mapper matches canonical native state. Both initial unknown and previously
occupied terminal cases covered. Same stamp retry/conflict/reset/immutable query
contracts retained. Exact optical and LiDAR accepted input sets checked, including
configured RGB-D limits, LiDAR short/long/negative-Z and zero/nonfinite cases.
No source-text assertions as behavioural acceptance.

Keep preceding physical ingress+owner+legacy source and installed suites (122
main tests+22 subtests before new cases), adjusting expectations only where this
plan explicitly supersedes inherited physical-band/range policy; retain old
conservative helper tests unchanged. Record old/new semantics per replaced test.
Build production closure and byte-compare owned runtime files, with stable source.
No Gazebo/controller run; full G closure remains pending. Missing any named
case => not_evaluated, zero failures/errors/skips required after repair.

## Procedure/evidence

Root docs/status/evidence/loading_tolerance_go/20261114/g_physical_semantics/.
Store exact baseline probe script/results, analytic input arrays and reference
coordinates, native probe source/compile/results, revision/dirty/source hashes,
unique per-attempt logs/JUnit and replay CDRs for wire cases. Existing source and
installed pytest runner adapted with explicit file list; receipts record actual
commands before execution. Build73 via scripts/production/build.sh --evidence
 docs/status/evidence/loading_tolerance_go/20261114/build73. Cap512MiB component;
failed input/fixture/trace durable before edits or rerun, no scored physical budget
consumed. Commit only owned changes; role/thread completion names real revision.

Empty initialization, production backend selection, G three-box, mixed-source
and real ULD acceptance, near-wall physical sensor accuracy and efficiency are
not proven by these finite algorithm/interface cases. Parent goal remains active.

## Supplemental traversal verification (same scope)

New native DDA additionally checks256 deterministic seeded rays against an
independent per-voxel segment/AABB oracle over4x4x4 active/inactive cells. Expected
set equality for every case; failed original origin/end/mask/sets saved as NPZ.
This adds algorithm coverage without changing the frozen physical contract or
inferring a production reliability target.

Final install qualification uses build74 after moving the production transaction
wrapper out of the legacy conservative-ray module into cargo_depth_integration.
Build73 and its installed01 result are retained as intermediate evidence; final
source03/installed02 receipts and post-build replay cover the final implementation.
