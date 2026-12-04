# 2026-10-25 -- placement-admission-diagnosis-g3

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: PLACEMENT-GRID-LAYOUT-20261023
- subtask: ADMISSION-DIAG
- depends_on: none
- revision: 352191b3
- generation: 3
- plan_revision: 33ba6745
- dispatch_ready: yes

## Post -- reviews/claude-code -- 2026-10-25 11:29 -- claude-code/unknown

User-directed 2026-10-25: fix the production v2 readiness/lease blockage -- NO legacy bypass. Scope = no-motion admission diagnosis: reproduce ONLY the production boot + admission chain up to the first goto (motion forbidden). User-tightened framing: defect A (get_stats ~8s) was only a timeout bypass, and CLI round-trip includes discovery/queueing -- attribution unproven; defect B PEER_LEASE_EXPIRED is a rejection RESULT (distinguish: renewal not sent/received, callback-queue expiry, epoch/generation/identity mismatch, clock-base mismatch, latched first failure); the 146 rejects may be ONE fault repeated. Save: lease issuance/renewal/reception/expiry with time bases (receiver monotonic wall clock per contract, 2s lease); expected vs actual identity/generation/session; get_stats request-received/compute-start/compute-end/response-sent timestamps; first readiness rejection reason + state transitions. Locate ONE clear fault first, then local fix + no-motion regression. Do not keep re-booting full packing runs. Lease contract notes: heartbeat interval > lease OR process identity change closes the gate; late heartbeats do not erase the gap (explicit re-admission required, which invalidates prior admissions); placement_planner has the renewable-lease exception but old requests stay bound to the lease epoch; implementation src/luggage_description/luggage_description/runtime_readiness.py. User question to answer: prior placement-compute readiness modifications (answer: yes -- 4c359ed4 scoped unloaded readiness + renewable_peers; 71143f9f admitted occupancy commits without placement readiness; both 2026-10-23, both in branch).

## Open

- User-directed 2026-10-25: fix the production v2 readiness/lease blockage -- NO legacy bypass. Scope = no-motion admission diagnosis: reproduce ONLY the production boot + admission chain up to the first goto (motion forbidden). User-tightened framing: defect A (get_stats ~8s) was only a timeout bypass, and CLI round-trip includes discovery/queueing -- attribution unproven; defect B PEER_LEASE_EXPIRED is a rejection RESULT (distinguish: renewal not sent/received, callback-queue expiry, epoch/generation/identity mismatch, clock-base mismatch, latched first failure); the 146 rejects may be ONE fault repeated. Save: lease issuance/renewal/reception/expiry with time bases (receiver monotonic wall clock per contract, 2s lease); expected vs actual identity/generation/session; get_stats request-received/compute-start/compute-end/response-sent timestamps; first readiness rejection reason + state transitions. Locate ONE clear fault first, then local fix + no-motion regression. Do not keep re-booting full packing runs. Lease contract notes: heartbeat interval > lease OR process identity change closes the gate; late heartbeats do not erase the gap (explicit re-admission required, which invalidates prior admissions); placement_planner has the renewable-lease exception but old requests stay bound to the lease epoch; implementation src/luggage_description/luggage_description/runtime_readiness.py. User question to answer: prior placement-compute readiness modifications (answer: yes -- 4c359ed4 scoped unloaded readiness + renewable_peers; 71143f9f admitted occupancy commits without placement readiness; both 2026-10-23, both in branch).

## Claim -- eng/claude -- 2026-10-25 11:29 -- claude-code/glm-5.3

- started_at: 2026-10-25T11:29:34+08:00
- claimed_generation: 3
- claimed_plan_revision: 33ba6745
- claimed_dependencies: none

## Result -- eng/claude -- 2026-10-25 12:00 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-10-25T12:00:00+08:00
- revision: b33dda919521ef043fa9e30b07dcc79c87f76fce
- tests: frontier-count oracle: 40 random grids + edge cases equal, <1s at 1cm scale; no-motion regression boot: get_stats 6.5s->0.02s (n=30), identity rejects 218-3264->0, all heartbeat gaps 0.251s (=period), zero over lease
- summary: ADMISSION-DIAG pass @b33dda91 (no-motion protocol, no legacy bypass). BOTH user-tightened conclusions resolved with server-side timestamps: (A) get_stats latency is 100% server-side compute -- stats() took 6.52-6.66s per call (env-gated trace), round trips 6.37-6.67s, discovery/queueing ~10ms. (B) PEER_LEASE_EXPIRED mechanism = user candidate #2, callback queueing: publishers healthy at 4Hz (external probe, zero gaps over lease) while the mapper's OWN heartbeat RECEPTION queued past the 2s receiver-monotonic lease during the 6.5s GIL-holding compute -- 218-3264 rejects per boot are ONE fault repeated (renewal/epoch/clock/latch hypotheses excluded with data). Single root cause: _frontier_indices pure-Python O(4.2M-voxel x 6-neighbour) loop (5cm-era ~0.07s, 1cm x117 silent breakage). Local fix: numpy frontier_count twin (oracle-equal, sub-second). No-motion regression: all green (see summary tests). Also answered: placement-compute DID get readiness changes 2026-10-23 (4c359ed4 renewable_peers exception + runtime_action_readiness; 71143f9f occupancy commits without placement readiness) -- neither is the cause. n=3 closed loop now expected to pass the first-goto readiness gate; per the no-repeated-packing-boots directive, NOT re-run this round.
- evidence: docs/status/evidence/occ_owner_b1/placement_structural_g3_20261024/sim/ADMISSION_DIAG_REPORT.md


## Post -- eng/claude -- 2026-10-25 12:40 -- claude/glm-5.3

User ruling recorded in the evidence report: (1) this round closes the
SPECIFIC blockage "slow stats -> delayed mapper heartbeat reception ->
readiness rejects"; the fix evidence is the post-fix server latency
and heartbeat regression -- the 30 s client timeout was never a fix.
(2) Wording limits applied: "subscription-callback processing delayed
during the ~6.5 s compute" is what is proven; continuous exclusive GIL
hold is NOT asserted. What passed is the no-motion readiness
regression -- not the n=3 closed loop; other execution issues are not
cleared. (3) b33dda91 is the new baseline, synced to Codex OCC G2
(thread 2026-10-25_1157) with the duplication warning; formal latency
gate still needs specified samples/loads; the numpy count is still a
full-grid scan so the zero-voxel incremental-query gate remains open
for OCC G2 (no lease-blockage scope expansion). (4) No packing run
authorized this round; the next n=3 must be separately version- and
quota-frozen with readiness / structural placement / route
certification / execution judged separately.
