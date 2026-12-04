- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PLACEMENT-GRID-LAYOUT-20261023
- subtask: ADMISSION-DIAG
- base_revision: 352191b3
- plan_revision: 33ba6745
- started_at: 2026-10-25T11:29:00+08:00
- completed_at: 2026-10-25T12:10:00+08:00

## Summary

No-motion admission diagnosis per user protocol (locate ONE fault ->
local fix -> no-motion regression; no legacy bypass; no repeated full
packing boots). Root cause located with a server-side env-gated trace
plus an external heartbeat/lease probe: CargoVolumeMapper.stats() ->
_frontier_indices() is a pure-Python O(4.2M voxels x 6-neighbour) loop
taking 6.5-6.7 s per get_stats call, 100% of the round-trip latency
(discovery/queueing ~10 ms), and during that compute the same
process's identity-heartbeat subscription-callback PROCESSING is
delayed past the 2 s receiver-monotonic lease (phenomenon proven;
continuous exclusive GIL hold NOT asserted -- scheduling detail
unmeasured) -- the mapper's readiness gate then observes
healthy 4 Hz peers at 2-20 s gaps and rejects 218-3264 reports per
boot (PEER_LEASE_EXPIRED). Publisher-side health verified externally
(zero gaps over lease); renewal-not-sent, epoch/identity mismatch,
clock-base, and latched-first-failure all excluded with data. The 146+
(really 3264) rejects were one fault repeated, as the user suspected.
5 cm-era cost was ~0.07 s; the 1 cm grid (117x) broke it silently --
matching the 10-15-passes / 10-23-fails timeline. Fix: numpy
frontier_count twin (oracle-equal on 40 random grids + edges,
sub-second at 1 cm). No-motion regression: get_stats 6.5 -> 0.02 s
(n=30), identity rejects -> 0, every peer's heartbeat gap exactly the
0.25 s period, zero over lease. Also answered the user's question:
placement compute DID get readiness changes 2026-10-23 (4c359d4
renewable_peers exception + runtime_action_readiness; 71143f9f
occupancy commits without placement readiness) -- neither is the
cause.

## Changed

- src/luggage_perception/luggage_perception/cargo_volume_mapper.py
  (frontier_count; stats uses the count)
- src/luggage_perception/scripts/cargo_volume_mapper_node.py
  (env-gated [map-stats-trace] timestamps)
- src/luggage_perception/test/test_frontier_count_vectorized.py (new)
- scripts/g3/admission_lease_probe.py (new diagnostic)
- Commit b33dda91 on agent/eng/integration-prior-g1 (clean tree).

## Verification

- Oracle tests 3/3 (random grids, edges, 1cm-scale speed).
- Diagnostic boots admission_diag_03/04 (fault captured with
  timestamps) + admission_regression_01 (all green, no motion).

## Result

- pass, scope-limited per user ruling 2026-10-25: this closes THE
  specific blockage (slow stats -> delayed heartbeat reception ->
  readiness rejects); the fix evidence is the post-fix latency +
  heartbeat regression (the 30 s client timeout was NOT a fix). What
  passed is the NO-MOTION readiness regression -- not an n=3
  closed-loop, and other execution issues are not cleared. b33dda91
  is the new baseline (synced to Codex OCC G2 thread 2026-10-25_1157;
  formal latency gate still needs specified samples/loads; the numpy
  count remains a full-grid scan -- the zero-voxel incremental-query
  gate is still open for OCC G2 without lease-blockage scope
  expansion). No packing run authorized this round; the next n=3 must
  be separately version/quota-frozen with readiness / structural
  placement / route certification / execution judged separately.

## Pointers

- docs/status/evidence/occ_owner_b1/placement_structural_g3_20261024/
  sim/ADMISSION_DIAG_REPORT.md (+ diag/regression run dirs)

## Requirement

Historical task context: `docs/agents/discuss/2026-10-25_1129_placement-admission-diagnosis-g3.md`. This is a provenance reference, not a new requirement.

> User-directed 2026-10-25: fix the production v2 readiness/lease blockage -- NO legacy bypass. Scope = no-motion admission diagnosis: reproduce ONLY the production boot + admission chain up to the first goto (motion forbidden). User-tightened framing: defect A (get_stats ~8s) was only a timeout bypass, and CLI round-trip includes discovery/queueing -- attribution unproven; defect B PEER_LEASE_EXPIRED is a rejection RESULT (distinguish: renewal not sent/received, callback-queue expiry, epoch/generation/identity mismatch, clock-base mismatch, latched first failure); the 146 rejects may be ONE fault repeated. Save: lease issuance/renewal/reception/expiry with time bases (receiver monotonic wall clock per contract, 2s lease); expected vs actual identity/generation/session; get_stats request-received/compute-start/compute-end/response-sent timestamps; first readiness rejection reason + state transitions. Locate ONE clear fault first, then local fix + no-motion regression. Do not keep re-booting full packing runs. Lease contract notes: heartbeat interval > lease OR process identity change closes the gate; late heartbeats do not erase the gap (explicit re-admission required, which invalidates prior admissions); placement_planner has the renewable-lease exception but old requests stay bound to the lease epoch; implementation src/luggage_description/luggage_description/runtime_readiness.py. User question to answer: prior placement-compute readiness modifications (answer: yes -- 4c359ed4 scoped unloaded readiness + renewable_peers; 71143f9f admitted occupancy commits without placement readiness; both 2026-10-23, both in branch).
