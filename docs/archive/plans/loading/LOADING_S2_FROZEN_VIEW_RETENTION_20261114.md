# S2 selected-camera retention with frozen observation

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-FROZEN-VIEW-RETENTION
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: 31b9e37baae0853970ffe5e5c75bf5cdabff66d3
- depends_on: S2-SIM-WORKSPACE-WIRING

## Evidence and intended behavior

Actual18 selects a complete injected acquisition and returns16support probes.
All16ExecutePickupViewV2 requests reject before geometric planning because exact
camera inputs were evicted from rolling history. Quality snapshot was frozen;
its camera inputs were not. Exact eviction time/availability at freeze unknown.
O_TRIGGERED_VIEW_18_REPORT.md is authoritative;no further same-generation run.

Retain immutable optional camera inputs at the same existing quality retention
boundary,within unchanged record/byte/lifetime limits. GetPickupViewEvidenceV2
accepts an explicit optional frozen binding;bound reads use only that retention,
unbound legacy reads keep exact rolling-domain behavior. No latest substitution,
new support,pixel filling or changed geometry/quality/motion tolerances.

Store quality context separately from optional camera reference within one
retained entry so dropping optional camera bytes never changes quality context
identity. Existing max_bytes accounts quality+camera. New mandatory quality may
drop optional camera references first,then applies existing row eviction rules;
new optional images cannot evict existing quality rows. Missing/oversize camera
keeps quality retention usable,returns explicit camera reason. Stream publication
alone cannot evict task-owned retained camera. Same binding read/re-retain does
not renew expiry or reacquire a previously missing/evicted camera.

Get bound reads validate domain/detection/generation,existing binding and current
model policy before and after copying. Expiry,revocation,identity/model change,
missing camera or pressure refuse without partial payload or unbound fallback.
Keep existing post-seal coverage and empty-arm/view execution gates unchanged.
Expose camera-retained reason and actual retained bytes in Retain response for
runtime evidence;record diagnostic metadata only,not another authorization gate.
Rebuild all generated interfaces/consumers together;no mixed binaries.

## Scope

Frozen observation owner/store,read-only view service,detector registration and
view prepare owner binding forwarding;two existing service definitions,closest
normative architecture/README,focused tests/install checks. No perception fitting,
confidence,cache capacity,expiry default,packing,scene geometry or MoveIt changes.
No Gazebo in this repair unit;actual qualification needs a new frozen generation.

## Decision-complete acceptance

One deterministic suite repeated once for source and once for installed mode;
AND over named cases below,not an empirical reliability or performance estimate.
All named cases executed,0fail/skip. Missing cases=>not_evaluated.

1. Before fix reproduce source mechanism with an actual typed view context:
   freeze quality,exceed rolling camera budget,unbound exact view reports evicted;
   quality remains available. Preserve this pre-change baseline and raw inputs.
2. After fix freeze same acquisition,exceed rolling optional-view budget with
   >=3new publications;bound view bytes/digest remain exact and quality valid,
   unbound view refused. Lifetime unchanged when queried/re-retained repeatedly.
3. Stream pressure before freeze:camera already missing stays explicitly missing;
   quality retain still succeeds and bound query has no fallback.
4. Exact limits:quality-only size fits;camera fit/one-byte-over boundary;optional
   camera admission never removes a quality row;mandatory quality can evict only
   optional camera references without replacing its quality-context identity;
   retained total bytes never exceeds max_bytes. No larger configured defaults.
5. Explicit expiry/revoke/identity reset/policy change,wrong binding/hash/domain/
   detection/generation and revoke-during-copy all refuse with empty wire payload.
6. Actual generated CDR roundtrips and isolated real ROS service-client bound read
   after rolling pressure succeed with exact digest. Threads/nodes shut down.
7. Actual PickupViewPrepareOwner forwards its retained observation binding;its
   repeated prepare/check paths use bound reads. Existing ordinary quality and
   recovery/owner tests continue passing. No robot or vacuum effects offline.
8. Exact source command via scripts/production/run.sh /usr/bin/python3
   scripts/production/test_source.py src/luggage_perception/test/test_frozen_pickup_view.py
   src/luggage_perception/test/test_frozen_suction_observation.py
   src/luggage_perception/test/test_frozen_suction_service.py
   src/luggage_perception/test/test_pickup_view_service.py
   src/luggage_planning/test/test_pickup_view_owner.py -q.
   Include directly affected view reprepare/recovery tests in same finite gate.
9. Coordinated scripts/production/build.sh --evidence fresh build47 succeeds,
   source drift=[],check_install all pass. Installed application import paths and
   bytes verified,repeat same tests using installed modules/generated interfaces.
   Preserve failures,commit only owned source,and record exact count/time/logs.

## Evidence/caps

Under docs/status/evidence/loading_tolerance_go/20261114/frozen_view_retention/:
revision/dirty/source originals,plan hash,commands/env,pre-change reproduction,
per-case typed input/output CDR and numeric byte/digest/clock/pressure state,
pytest logs/JUnit/source hashes,real ROS terminal teardown and installed origins.
128MiB suite cap;build/install separate. On first failure preserve exact case
before fix/repeat;finite offline runs only. No motion-sample or live recovery
success claim from these tests. Full goal retains S2,G/O,mixed-source,independent
Atlas/route evaluation,compact deepest stacking and real ULD qualification.
