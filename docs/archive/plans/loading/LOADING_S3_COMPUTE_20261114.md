# Production ComputePlacement consumes the shared native snapshot

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-COMPUTE
- generation: 1
- depends_on: S3-G-PORT
- base_revision: fcf1bf0c968b8aa8d58e46528425fc4c767f008e

## Measured starting point and scope

Current source production G ComputePlacement independently reads surface/dense,
default volume_grid_g_cells=false permits verifier=None, and typed surface-to-
solver conversion drops native XY origin. Existing scripted tests exercise this
actual branch; obtain bounded before probes before change. Replace both production
O/G ComputePlacement paths with shared snapshot readers and common conversion;
remove G parallel paging, no topic fallback. Preserve O semantics, exact native
origin/shape/resolution/states/active and backend-qualified acquisition/generation.
Default G requires full evidence. Deprecated volume_grid_g_cells=false explicitly
refuses in G production; legacy volume_evidence_source="" remains labelled topic-
only compatibility and cannot authorize whole-operation planning. No perception,
fusion, margins, placement order or route changes. Keep one caller deadline and
late-token cleanup. Common prepare/execution wiring remains next S3 unit, not
claimed complete by this prerequisite.

Before claiming production G read readiness, measure one actual ROS full native
1cm deploy_update hull snapshot using actual Store and generated service CDRs.
Original5s token remains unchanged. If it expires, preserve failure evidence,
localize owner/RPC/adapter costs then repair read-only export or paging; do not
extend TTL, coarsen native grid, fake occupancy or bypass volume. This diagnostic
is not a production latency SLA. Startup is rehearsable; budget is wall-clock
120s/read attempt after service ready. Changes require a new frozen attempt.

## Acceptance

Finite once-per-case source and installed runs, all required cases AND,0fail/
error/skip; no reliability claim. At least12new behavioral cases across actual
production method/typed service input: G positive source with non-null full
verifier; unknown/occupied/inactive refuse candidate volume; native nondivisible
origin preserved; epoch/config/grid/admission disagreement refuses; no topic
fallback; full-evidence-disabled production config refuses; timeout releases;
O returns equivalent native solver geometry; real ComputePlacementV2 service
receives measured input/VALID state/robot-state and responds using G snapshot.
Successful result must include physically possible non-hardcoded candidates from
observed evidence; absence of fit may be explicit valid no-slot, but at least one
positive candidate service sample required. Missing sample =>not_evaluated.

Native1cm full-domain G fixture required positive captured+released, complete
state/active planes/owner checksum equal, geometry/epoch/acquisition bound;
report acquisition/surface/page/assembly/cleanup stage times and original token
age, native cells/page counts. Analytic observed map is not realistic perception
or whole-robot validation. No real-error claims from this fixture.

Run focused ComputePlacement/input/native-origin/volume tests and shared O/G
snapshot suites, plus existing s3_g_port main gate source+installed; at least one
actual ROS G node/ComputePlacementV2 roundtrip per profile. Old G scripted tests
must be replaced by actual new production-path coverage, not retained by an
unreachable compatibility branch. Build full12package closure after source is
stable, installed imports/bytes identical to frozen source; record revision,
foreign dirty baseline and exact plan SHA/commands/nodeids/Junit/teardown.

## Evidence

| Boundary | T1 | Trigger | T2 | Window | Budget | Replay |
|---|---|---|---|---|---|---|
| Owner/query | identity/grid/token/request/stage times | token expiry/read mismatch | request+responseCDRs/fixture points/descriptor/config | one full capture | 64MiB | retained native pytest command |
| Compute/admission | request/source/generation/native surface+volume/result | wrong candidate/no expected sample/refusal | CDRs+replay inputs+reason/Junit | one case | 16MiB | exact nodeid |
| Build/install | hashes/paths/timing | drift/failure | manifests/byteparity/logs | one build | 128MiB | retained command |

Total2GiB; no new archived wire change intended. Capture complete/source stable
required. Before repair/rerun, preserve failed case boundary data and manifest.
No simulator needed; no scored physical budget consumed. Role note/closest
normative placement documentation/owned commit. Parent and S3 remain open until
production prepare/runtime/common ingress/current Owholechain and later G
lifecycle/3box/mixedsources/independent eval requirements actually pass.
