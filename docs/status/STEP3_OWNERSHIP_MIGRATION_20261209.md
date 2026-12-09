# STEP3 ownership migration status

Latest implementation and outstanding acceptance gates: [STEP3_MEMORY_ACCEPTANCE_20261209.md](STEP3_MEMORY_ACCEPTANCE_20261209.md). The scaffold notes below are historical; runtime event integration and compact storage now exist, but the full performance gate remains open.

User explicitly requested STEP3 while STEP2 full-preparation gates remain incomplete. This is not acceptance of STEP2. Isolated worktree/install-plan-opt; no main install or simulation.

Implemented immutable physical-allocation ownership primitive: strong identity references, shared byte allocation single charge, equal but separately allocated buffers separately charged, owner-set replacement with acquire-before-release, last-owner release, transaction validation before mutation, debug full reconciliation. No semantic cache authority.

8 installed controls pass (3 new ledger tests and5 unchanged IncrementalMemory controls). Random1000 ownership transactions reconcile against independent live allocation union; duplicate replacement has zero reference delta; invalid input preserves prior state.

Production is intentionally still on the old scanner: retained_state includes externally mutated phase queries, input-key caches, scheduler cursors/positions/bindings; trace aliases the caller list. Simply skipping unchanged top-level roots would miss nested growth. Ledger payload count is not a total resource cost: index/container fees and reservations are not implemented. No claim of80% accounting reduction or<20% index share.

Remaining migration boundaries, in order:
1. Add metadata/index accounting and explicit byte-block leases at source snapshot/phase request/result creation; preserve same physical buffers across owners.
2. Migrate external mutable writer contracts (trace, input keys, phase_inputs, cursor advance transactions, positions/bindings); each mutation reports additions/removals.
3. Integrate shadow reconciliation with unchanged scanner, prove resource limit/eviction/pinned/cancellation/late-result controls. Only then remove scheduler full scans.
4. Separate immutable float64 path representation, full consumer/serialization/hash/endpoint checks; no ndarray writable backing alias. Resource trigger can legitimately differ after representation change, but1GiB cap/policy remain.
5. Frozen run03/high-scan performance and memory gates; full preparation acceptance not yet run.

Evidence docs/status/evidence/planning_step1_4/20261209/step3/manifest.json. All finite tests completed; STEP3 remains in progress.

## Metadata/reservation follow-up

Added explicit conservative index/owner handle charges and per-owner construction reservations. payload/metadata/reserved are separate; total reads sum maintained counters plus constant-time dictionary capacity sizes. Owner replacement updates changed owner's handles only. Full audit independently reconciles counters, reference counts and payload ownership. This accounting model is not RSS nor yet byte-equivalent to legacy scanner fees; it must not be used for production resource admission until migration/reconciliation gates.9 installed tests pass. External mutable writers, shadow integration, compact paths and performance acceptance remain incomplete.

User reaffirmed order: finish STEP3; return to full STEP2 preparation profile, score reuse/proven pruning and deduplicated-only experiment; then STEP4; observation P0 must have verified repair evidence before G3/G4. Earlier STEP2 prefix results do not waive its complete-preparation gate.
