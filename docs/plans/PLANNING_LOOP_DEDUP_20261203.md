# Planning loop deduplication and guarded prefetch

User-approved plan, 2026-12-03. Base a45f2ff2 plus inventoried standard-colcon and
canonical-driver fixes. Independent workspace; preserve the original dirty tree.
No placement, geometry, quota, solver or envelope changes; no remote push.

## Stages

1. Owned MoveIt stop transport, terminal plus fresh measured standstill
   (<=.01rad/s for100ms; unresolved after5s retains ownership); canonical map
   consumer; valid zero map revision and bounded malformed-receipt isolation.
2. Request-scoped byte-to-semantic scene memoization, exact byte confirmation,
   unchanged complete keys, memory accounting and explicit interning timing.
3. Immutable map/page/scene reuse with fresh leases, cargo and world identity;
   merge identical barrier/dispatch checks. Preserve full suffix scope and
   current start/attachment/source admission; avoid redundant rejection/retry.
4. One read-only next-suffix prefetch, same known attachment phase only, no
   barrier crossing, immutable context,5s within existing deadline, no parallel
   native calls. Modes reference/deduplicated/prefetched; default reference.

## Acceptance

Installed modules only, standard build/install/log; freeze source/config/tools,
dependencies and inputs per generation. EIT*,ordered route,shortcut+TOTG,
1200s prepare/execution,32/64/32 quotas,1GiB unchanged; accepted fresh top ends
extra observations. No optimization authorization from a cache hit.

Mandatory controls: equal scene bytes; padding-normalized keys; complete identity
changes; same map revision changed cargo/ACM; in-flight coalescing; barrier reuse;
stale observation; single changed-map refresh; new blockers; changed support;
zero-map receipts; missing/conflicting receipts; epoch isolation; cancellation and
late acceptance; unresolved-stop ownership; prefetch start mismatch; barrier
invalidation; timeout/resource/cleanup. All assertions pass; controllable clocks.

Offline: single01 28-candidate RC1 A/B three alternating rounds; single01
execution protocol A/B/C three rounds; case0..2 seed0 complete preparation A/B
three rounds (AB,BA,AB),18 cells. Fixed core group and load recorded. Preserve
all attempts. RC1 wall reduction>=80%,keys100% equal. B certificate count>=A;
median per-case paired preparation reduction>=20%,minimum two cases both3/3.
B protocol wall reduction>=25%,no duplicate native calls for identical inputs.
No layout regression attributed to speed; stochastic differences reported.

Live: one Gazebo,existing148GiB free/collector gates; wiring and stop controls
first. Single box A/B/C three repetitions,ABC/BCA/CAB,fresh worlds. B gap median
reduction>=20% vsA,cycle no regression. C>=3real prefetch reuses,gap reduction
>=10% vsB,cycle no regression; otherwise selectB. Each selectable mode single3/3;
selected mode original3 once must3/3 before default promotion. No rerun-to-pass,
quota tuning or general reliability/capacity claim. Missing gates not_evaluated.

## Evidence and delivery

Primary docs/status/evidence/planning_loop_dedup/20261203: T0 identities/results,
T1 bounded timing/call references,T2 replayable failures. Heavy data once;
existing collector format. Independent stage commits and final report. Keep
overlapping wall costs separate; report movement,gaps and stop latency directly.
