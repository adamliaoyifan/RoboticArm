# Shared snapshot contracts and G single-token reader

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-G-PORT
- generation: 1
- depends_on: S3-G-SNAPSHOT
- base_revision: 56d2188b1545a75d79cf3e370575cf27297baee1

## Scope

Extract MapVolume/MapSnapshot and the snapshot port protocol into luggage_mapping,
keeping existing Observer names as compatibility aliases. Implement G read-only
adapter: qualified summary source, FULL surface and dense pages share one token,
full five-leg identity, native grid and original acquisition. No O/G fusion,
perception, placement ordering, collision margin or planning behavior changes.
Add owner-exported dense active bytes from the same frozen blocks: inactive is
not free and not inferred by the consumer. Archive generated old schema first.
Source code and production install both rebuilt and verified. Production consumer
wiring follows in S3-RUNTIME; this bounded prerequisite does not close S3 or G
execution. Explicit G initialization remains S4.

A refresh checks backend/config/epoch/generation, monotonic revisions/acquisition,
then exact relevant content. Repeated observations do not restamp old evidence.
Every RPC uses one caller deadline; late acquisition and any failed capture must
release its token. Release acknowledgement is drained before a new capture;
release failure is observable. No token renewal, source/topic fallback or merging.

## Acceptance

Finite deterministic source and installed runs, once per case, all AND, zero
failures/errors/skips; no reliability/SLA/real uncertainty claim. At least 24 new
behavioral samples: positive actual Store+CDR capture; distinct inactive/unknown;
more than one dense page same token; changed identity/grid/frame/cursor/state/
active/surface mismatch refuses; stale/future stamps refuse; caller expected
backend epoch/revision mismatch refuses; current content unchanged vs changed;
reset/config/generation refusal; acquired token released on each failure;
late acquisition released and delayed/failed release visible; one real ROS
service roundtrip through actual reader with CDR boundaries and joined executor.
At least one positive and one refusal per ROS fixture; missing sample is
not_evaluated. Surface is owner projection, not rederived using O assumptions.

Run focused mapping + G query/Store/lifecycle/placement regression suites plus
existing main s3_g_snapshot gate in source and installed profiles. Preserve
exact nodeids/argv/env/Junit/config/source hashes before/after, installed origin
checks, old-schema reader before/after, build/install receipt. Frozen source and
foreign dirty baseline must remain stable during each run. No Gazebo budget.

## Evidence

| Boundary | T1 | Trigger | T2 | Window | Budget | Replay |
|---|---|---|---|---|---|---|
| G owner/port | identity/token/grid/page/source/stamp/status | discrepancy/timeout | exact request/response CDR and fixture parameters | one case | 16MiB/case | retained pytest nodeid |
| Port/consumer | surface/full volume/provenance/content result | invalid admission or missing cleanup | input/output and serialized immutable snapshot | one case | 16MiB/case | exact test command |
| ROS | domain/latency/terminal/leases | missing terminal/capture | CDR/worker exits/manifest | one fixture | 64MiB | retained argv |
| Build/install | hash/path/timing | drift/failure | logs/origin checks/oldreader receipt | one build | 128MiB | build receipt |

Total retained 2GiB plus128MiB old generated schema. Capture completeness and
source stability required; preserve failed directories before repair, use new
attempt directories. No real measurements claimed.

## User notification

2026-11-14: observed loose three-box layout and requested deepest stack first,
then outward. Current policy is floor-first, depth within layer; keep as explicit
strategy review, do not silently change during G/O work. Need actual scored
candidate/rejection records before assigning root cause to compute placement.
