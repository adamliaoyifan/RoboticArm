# Measured initial support reference and monotone departure

Owner eng/codex/gpt-6; parent LOADING-TOLERANCE-GO-20261113;
subtask S3-SUPPORT-REFERENCE generation1; depends_on S3-STATIC-DEPARTURE.
Base and exact plan revision f8de1f7cab7bc5cb83c965afdab5e573e62f70e7.

## Requirement and evidence

Job26 retains a complete failed physical attempt. Box1 complete; all16box2
local queries refuse before IK because a measured support datum differs from
configured platform top by-27.863micrometres. No physical collision established.
Keep generic perception/config/geometry/uncertainty/search budgets unchanged.
User previously authorized task tolerance and recommended-option progress;
optional preference question posted last turn has had more than60s without a
reply. Proceed with stated measured-reference recommendation, remaining open to
steering. This changes the initial-support contract explicitly, not its epsilon.

## Contract

The frozen nominal box relation derives from the same measured pickup geometry
(measured-support FULL_3D admission already exists). It is the initial state,
not an absolute calibration against configuration. Keep configured platform in
all scenes. For the named payload/support pair on pick_lift only, allow escape
from that initial model overlap. Do not interpret the initial discrepancy as
physical penetration or a real sensor-error bound. No added millimetre number,
shift/snap of observations, enlarged envelope, global ACM or new service wire.

Constructor retains valid support BOX, nominal-in-envelope binding, nominal
footprint inside support, fixed-orientation outward reference and fully clear
finish. Reject nominal body wholly below the support top: its observed top
must be above the configured support plane. Initial negative bottom gap alone
is not a refusal. The permission is bounded by the exact initial geometry and
ends on conservative clearance, not by a guessed absolute error limit.

While conservative payload overlaps support, for each of the8nominal and8
conservative vertices require its height along support normal to be no lower
than its own frozen initial value. For ordered path/controller samples also
require nondecreasing individual heights until clear. This is stronger than
checking only the lowest point, which can hide rotation of a different corner
into support. Stateless IK trials never update ordered progress. Once clear,
ordinary collision checks apply, footprint/monotonicity restrictions end, and
ordered re-entry is refused. Arithmetic epsilon remains1e-7m. No new allowance
for robot/platform, other objects or later carrying.

For a rigid payload point enclosed by the frozen conservative cuboid, its
support-normal coordinate is a convex combination of the cuboid vertices.
Nondecreasing heights for every vertex therefore prevent any enclosed point
from moving below its own initial support-normal coordinate at checked samples.
This proves non-worsening departure, not initial sensor accuracy, unobserved
contact forces, continuous collision freedom or hardware qualification.

## Scope and acceptance

| Unit | Files | Expected observations |
|---|---|---|
| policy | pickup_departure.hpp | shared local/final rule above, no wire or global tolerance change |
| analytical checks | pickup_departure_geometry_fixture.cpp/test_pickup_departure_geometry.py | all prior23cases remain represented; old nominal_penetration expectation explicitly superseded by permitted initial overlap plus downward-motion refusal; add at least7cases |
| contract | docs/architecture/production_orchestration.md | exact initial-reference and sampled non-worsening guarantees/limits |
| installed qualification | existing source/installed24group gate | all prior1439checks retained except intentional initial-overlap assertion update; >=1446checks/mode,0fail/error/skip |
| frozen native | new support_reference evidence harness | job26 exact box2 local yields>=1pick and>=1place branch; first-box six-leg certificate remains valid; old job23 carrying path with platform remains collision; targeted descent/other-object negative stays refused |

Analytical workload: baseline positive, normalized/tilted support, missing/
duplicate/frame/shape/binding/invalid dimensions, footprint, inward/lateral
reference, finish-not-clear, nonfinite, re-entry, unordered trials and clear
footprint remain. New cases cover datum below/above configuration, nominal
entirely below platform, descending after partial lift, swapped low corners
with unchanged minimum, conservative-only corner descent, rotated support with
initial discrepancy. Expected pass/refusal explicit in fixture. At least7new
checks; no skip. Tests compile the actual shared production header.

Repetitions: one complete analytical/source/installed matrix and one frozen
native matrix per unchanged final artifact; aggregate AND over required cases.
This finite regression defines behavior, not a per-box success-rate estimate.
No production success-rate/latency target inferred. Missing native reply or
positive witness => incomplete/not_evaluated. Preserve negatives and all failed
rehearsals. No product edits during a scored physical run; this component makes
no new physical-baseline claim.

## Procedure and evidence

Fresh root docs/status/evidence/loading_tolerance_go/20261114/support_reference/.
Run source targeted geometry first via scripts/production/run.sh /usr/bin/python3
scripts/production/test_source.py -q src/luggage_planning/test/test_pickup_departure_geometry.py.
Build scripts/production/build.sh --evidence .../build70; then existing24groups
through copied gate.py source source01 and installed installed01 under new root,
using same actual full-model binaries and isolated domains173-176, serial only.
Native harness starts read-only local/validator services on176, exact captured
model/scenes/CDRs,<=30s readiness and<=30s/query; no actuator/Gazebo/GT.
Entire component<=2GiB. Preserve original raw requests/responses/hashes,
source/build/install/test XML, stage timings and lifecycle before cleanup.
Failed cases include boundary plus upstream input and downstream result;
analytical compile/assert output durable, native exact CDR and node logs durable.
Snapshot source-before/after and foreign dirty state; stage only owned paths.
Qualification requires0source drift, source-installed byte equality, all native
children terminal/exit0 and workers joined. Runtime source archive binds tested
bytes even when build precedes owned commit. Update role/thread, commit only
owned files, close this component; supersede O regression to next generation
with this dependency before a NEW full-model three-box physical attempt.
