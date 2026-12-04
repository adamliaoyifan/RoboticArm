# S2 exact acquisition inputs for later stationary-box association

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-ASSOCIATION-INPUTS
- owner: eng/codex/gpt-6
- generation: 1
- base_revision: d6e2a276e6268a295bd033a9ab80af039518ac53
- worktree: /tmp/elfin_loading_view_acquisition
- coordination_root: /home/adamliao/work/elfin_humble_ws

## Scope and invariants

Implement optional immutable exact RGB and all same-frame reported YOLO candidate
metadata, preserving the selected ROI index, for the existing exact-domain view
evidence service. Extend its wire contract with coordinated interface rebuild;
no old/new binary interoperability claim. The node reuses its existing eight-entry
RGB history and actual input stamp/frame/encoding. Never use latest RGB, planned
box geometry, simulator truth or an ID as proof of cross-view identity.

Preserve confidence/area/tie ordering used to select the current ROI. Keep every
reported competing candidate, including duplicates and held flags. Complete means
the entire received list, not complete detection of the physical scene. Missing,
wrong-stamp/frame/layout, unsupported or over-budget association inputs leave the
existing depth/domain/quality evidence available with an explicit reason; they
must not create a latest-frame substitution or a new quality gate. Immutable
owned bytes, digest binding and existing nonrenewing history resource/TTL remain.

Use named transport byte/candidate limits only as resource bounds. No inferred
sensor accuracy, support filling, pose/dimension tolerance, motion, association
decision, fusion, recovery dispatch or production view default in this change.
Actual unique association and whole recovery remain required successor work.

## Procedure and acceptance

Implement in the isolated worktree while main d6e2a276/build23 is frozen for G3.
Do not change the primary source/install or start Gazebo. Before merging, close
the frozen G3 attempt and rebuild the whole coordinated production closure.

Finite constructed workload, one execution per case and AND conformance; no
production per-box reliability threshold or performance benefit is inferred.
Every named mechanism requires at least one triggered sample; zero is
not_evaluated. Commands, exact revisions, dirty diff, Python/environment, source
hashes, durations, junit and all fixture source are archived before each numbered
attempt under the evidence directory below. Preserve failed attempts.

1. Pure tests: immutable RGB/list ownership; all competing/duplicate candidates
   and stable selected index; same-ROI selection including ties; exact source
   stamp/frame/image size; missing RGB; unsupported encoding; malformed candidate;
   byte/count overflow; no truncation; no quality/TTL change. Expected every
   malformed optional input to yield an explicit unavailable reason and unchanged
   independent domain/quality samples, while valid exact inputs retain bytes.
2. Generated wire tests after isolated luggage_msgs build: rgb8 bytes, list,
   selected index and all metadata roundtrip through actual CDR; modified RGB,
   pool metadata/index/header and availability/digest refuse; absent optional
   inputs still roundtrip original depth. Use installed ROS Humble Python and
   freshly generated interfaces only; no old native binaries invoked.
3. Existing focused view evidence/service and directed quality/history suites:
   all applicable cases pass, exact original historical selection preserved;
   skipped optional ROS integration cases recorded separately, never counted pass.
4. Actual detector adapter behavior: exact RGB callback retention and consumed
   optional input handoff; no matching stamp/frame -> no association permission;
   original image normalization and normal suction output remain unchanged.
5. Commit isolated source with closest architecture documentation and focused
   tests. Record commit/test/build evidence. This task cannot close final S2,
   certify same-box matching or replace the pending full-model G3 regression.

Initial exact test commands (additional focused fixture names recorded in the
numbered gate manifest before execution):

```
/usr/bin/python3 scripts/production/test_source.py -q src/luggage_perception/test/test_pickup_view_association_inputs.py src/luggage_perception/test/test_pickup_view_evidence.py src/luggage_perception/test/test_pickup_view_service.py src/luggage_perception/test/test_acquisition_unavailability.py
```

Isolated interface build: source /opt/ros/humble and the primary production
local_setup only as declared external dependencies, then colcon build in the
isolated worktree with --packages-select luggage_msgs and separate local
build/install/log bases. Test shell prepends the isolated freshly generated
luggage_msgs local_setup. Do not install into install-production. Archive actual
full command and dependency prefixes. Whole native/production rebuild and
regression are integration work after G3; no partial ABI deployment.

## Dump matrix

| Boundary | Trigger | Payload/window | Budget and inspection |
|---|---|---|---|
| fixture source/metadata | every case | test inputs, expected verdict, exact source before execution | source archive and junit,32MiB |
| capture/optional refusal | exception or wrong verdict | exact small RGB/pool/depth fixture and reason, one case | pytest capture and replay fixture,32MiB |
| wire/service | mismatch/refusal | CDR request/response and source digests for finite cases | compressed CDR,64MiB |
| build/environment | failure | complete bounded build log and source/interface hashes |128MiB |

Total256MiB per attempt; no live sensor stream or simulator. Missing fixture,
truncated diagnostic, source drift or missing newly generated wire makes the
corresponding claim incomplete. Only progress scoped to observed coverage.

## Pointers

- docs/agents/reviews/2026-11-13_1944_loading-view-association-boundary.md
- docs/plans/LOADING_TOLERANCE_S2_ACTIVE_VIEW_REFINEMENT_20261113.md
- docs/status/evidence/loading_tolerance_go/20261113/view_association_inputs/
