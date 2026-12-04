# S3-COMPUTE immutable dense export repair supplement

Continuation of the existing S3-COMPUTE claim, base4948368c1b88b6f81e4644bacaa933d84b19152a;
original acceptance remains required. Parent scope unchanged. No Gazebo/hardware.

Measured failure: s3_compute/freshness02 has identical full query identity at both
qualified reads. Acquisition age189.591 ->2328.301ms breaches the unchanged1000ms
limit. Native04 reports67dense pages each visiting4,224,150cells/1300blocks. Cached
planes currently live on per-RPC wrappers, so pagination rebuilds them.

Implement one lazy immutable state+active projection per retained full identity,
shared by tokens/read wrappers. Independent per-generation lock; materialization
outside registry/owner transaction lock. Keep max2retained generations, charge
both possible dense planes for EACH retained generation before publication;
prune caches with generation retirement/reset/unavailable. Bytes immutable, map
fusion/datum/source age/token TTL/page/cursor semantics unchanged. Actual cache
miss counts examined cells/blocks; hits examine0. No primary-map mutation.

Finite acceptance: all original source/installed gates pass, zero failures/errors/
skips, plus >=8behavioral dense-export cases covering same-token pagination,
multiple tokens, partial/inactive domain, immutable old generation after update,
retirement/reset/unavailable, original5s expiry despite cache hit, concurrent
same-generation readers, summary/publish not blocked by projection construction,
and memory refusal including both retained projections. Each case once/profile;
AND over cases proves conformance only, not a reliability rate or latency SLA.

Run original native04 workload unchanged once source+installed: owner raw state/
active equal all4,344,244cells, original5s token,0sessions/joinedworkers. Report
full read and stage times, number of dense materializations (cold page vs warm
page work), retained/reserved bytes. No speed claim from changed stimuli.

Replay prior default1cm Compute diagnostic with original stimulus once after
repair, preserving named failure if any. Required default native1cm service
positive uses current deploy hull, resolution.01, default1000ms age/default500ms
robot freshness (20ms real joint-state publisher), and .03m measured box. Observe
an analytical flat patch[-.2,.2]^2 at floor+.001,81x81 measured endpoints (.005m
spacing), origin(0,0,floor+.6),3actual-stamped integration frames. This supplies
positive volume evidence without direct grid writes, future stamps, geometry
priors or a hardcoded goal. >=1algorithm-generated candidate required in both
source/installed profiles; missing sample=not_evaluated, refusal=failure, no
production acceptance. Do not shrink box or loosen gates to create a pass.
Analytical interface witness is not whole-robot/sensor-accuracy qualification.

Use actual ROS175serial; run scripts/production/test_source.py, retained gate.py
source/installed, full12package build after source stable and check_install.py.
Freeze tests/plan/commands/config/dirty source hashes, copied installed assets,
Junit/generated CDRs; original5s expiry and1000ms age unchanged. No scarce scored
physics budget. Before retry, failed fixture input/CDR/identity/timing must persist.

| Boundary | T1 | Trigger | T2 | Window | Limit | Replay |
|---|---|---|---|---|---|---|
| dense core/lifecycle | identity/pages/cold-work/cache-memory | wrong bytes/identity/expiry/deadlock | fixture,states/active,page results,thread completion | one case |16MiB | exact pytest nodeid |
| native service | source/RPC/age/stage times | default refusal/wrong candidates | analytical points,scene,CDRs,source-age trace,result | one compute |64MiB | retained native test |
| native full read | same-token grid/checksums/work | expiry/incomplete/mismatch | complete CDRs/raw planes | one capture |64MiB | retained probe.py |
| build/install | revision/hashes/origins | drift/build failure | log/manifest/byte parity | one build |128MiB | exact build command |

Supplement evidence root docs/status/evidence/loading_tolerance_go/20261114/s3_dense/;
2GiB total; no overwrite, manifests flushed before teardown; no all-value dumps.
Subtask remains open until default native Compute succeeds with full evidence.

## Measured assembly continuation

After projection reuse, original Compute stimulus still refuses at final age
1034.042ms (initial221.387ms); read0.822s. Native03 cProfile locates four
4,344,245-call Python generators in full-volume validation/boolean conversion;
profiled assembly1.045s is instrumented, not a latency comparison. Replace
per-cell Python validation with exact NumPy uint8 buffer predicates and retain
the immutable boolean tuple through builtin map. Declare python3-numpy in mapping
package dependencies; no state/mask/source policy change. Existing actual-CDR
corruption coverage plus high-byte state/mask cases must still reject, unknown
inactive semantics unchanged. Then rerun original full read (ROS175localhost1),
original failed Compute stimulus and specified densely observed positive. Retain
all before evidence; do not relax observation age or original token lifetime.
