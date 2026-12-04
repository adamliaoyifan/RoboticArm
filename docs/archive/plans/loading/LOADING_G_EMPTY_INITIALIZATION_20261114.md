# G explicit-empty initialization: owner, provenance and read boundary

Parent LOADING-TOLERANCE-GO-20261113; component G-EMPTY-INITIALIZATION generation1.
Owner eng/codex/gpt-6. Base and plan revision 32c071fa490fa15786e4073b5c0db7e6b036500c.
Depends on G-PHYSICAL-SEMANTICS. O finite three-box witness remains completed;
this component does not certify G whole-model execution.

## Contract and implementation

Use the existing Store transaction entry and a focused initialization module.
Explicit command binds producer grid_g, expected UUID epoch, effective config,
geometry, initialization ID and authority. Owner stamps acceptance in its ROS
clock. Once per owner lifetime; exact retry returns current state without writes,
changed content/successor ID refused. Reset removes declaration but not lifetime
usage. No initial declaration after measured evidence, pending facts or commits:
initialization must not erase a populated map. Replay after reset is refused.

Active native cells become declared free, outside cells remain unknown. Sensor
probability and sensor history remain untouched. Each measured update overrides
declaration at its own cells, even if configured fusion returns UNKNOWN. Removing
geometry restores actual sensor evidence, otherwise the still-current declaration.
All queries/projections agree; mixed free columns retain initial_empty confidence
until every active cell is measured. No new perception/margin/fusion thresholds.

Immutable snapshots and current source preserve declaration ID/by/stamp; first
sensor observation advances only measured fields, does not refresh declaration.
Initialization rotates UUID and becomes VALID only with normal index/projection
integrity. Sensor stamp and observed_revision stay zero until real integration.
Use existing OperationMapSourceV2 initialization fields and confidence vocabulary;
add source/confidence code3 to G query wire and adapt reader. Typed initializer
service uses string epoch, not O's uint64. Native grid resolution is unchanged.

## Acceptance workload and procedure

One deterministic run per matrix unit, both source and installed mode; each unit
must pass (100% required for these deterministic predicates, not a reliability
estimate). Minimum one sample per named unit, absent unit = not_evaluated.

- .01/.02/.05m active and inactive cells: exact FREE/UNKNOWN and source3; zero
  sensor log odds/history/stamps; surface at configured floor with initial_empty.
- Fresh, exact retry, changed authority/ID/config/geometry/producer/epoch,
  invalid clock, after measurement/commit/pending fact, reset and retry after reset:
  expected acceptance or refusal; refused commands leave all state unchanged.
- First hit -> OCCUPIED under unchanged defaults, first miss -> measured FREE;
  configured intermediate probability -> UNKNOWN, not declared FREE. Untouched
  cells remain declaration; outside hull untouched. Scalar/batch paths agree.
- Geometry overlay/removal restores declaration or measured history as applicable.
- Old frozen queries/snapshots stay immutable. New source wire round-trip retains
  UUID and declaration; measured update retains original declaration stamp;
  source, surface, dense and cell readbacks agree. G reader admits declaration
  age and rejects expired/mismatched source, without falsifying acquisition time.
- Actual ROS mapper construction exposes typed initializer; generated request/
  response serialization and real callback use the Store; source/install parity.
- Existing physical ingress, Store confirmation/lifecycle, query and G snapshot
  suites pass with zero failures/errors/skips. Exact test list frozen in runner
  before first test, commands: scripts/production/run.sh /usr/bin/python3
  docs/status/evidence/loading_tolerance_go/20261114/g_empty_initialization/run_tests.py
  source source01 (fresh attempts on repairs); scripts/production/build.sh
  --evidence docs/status/evidence/loading_tolerance_go/20261114/build75; same runner
  installed installed01. No Gazebo required. Build input hashes must stay stable,
  owned runtime modules must match installation. Preserve foreign dirty files.

## Evidence and dump matrix

Root docs/status/evidence/loading_tolerance_go/20261114/g_empty_initialization/.
T0 revision, dirty baseline, exact commands/environment, exit/timing, JUnit and
source fixtures; T1 each test case name and expected result. Each failure retains
full traceback plus exact deterministic fixture source and source module archive;
ROS boundary cases retain request/response CDR and source/snapshot state. Window
is one operation before/after, not a continuous sensor recording. Inputs contain
only analytical geometry; no GT enters production. Replay uses the same runner
and fresh attempt names. Per attempt 128MiB, total component 2GiB; no overwrite or
deletion of failed artifacts. Missing replay inputs => evidence incomplete.
Capture overhead is included in component timings; no latency benefit is claimed.

Production backend launch/driver selection, continuous paging, mixed-input full
model G three-box regression remain following components, not silently waived.
