# 2026-10-25 -- Structural integration blocker disposition

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Recommend preserving the production v2 path and investigating readiness/lease before further packing attempts. No new motion or repair dispatch in this turn. Component timings reported by the owner do not prove production adoption or full-cycle latency, since the live attempts did not reach structural search.

Increasing get_stats client timeout from 5s to30s plus retries is a timeout workaround, not evidence of resolved mapper latency or heartbeat scheduling. CLI end-to-end latency cannot alone distinguish discovery, queuing, computation and reply handling. The earlier heartbeat max<1s requirement remains relevant; a shared callback bottleneck could connect map latency and lease expiry, but causality is unproven.

Next bounded evidence should correlate lease issue/expiry, send/receive timestamps and clock domains, expected/observed identity and generation, process/session identity, callback queue/computation/reply boundaries and readiness transitions. Use no-motion production startup with executable or dry-run admission checks that cannot submit motion. Preserve original gates; only reproduce a measured fault before changing behavior. Separate stale identity, no renewal, scheduling starvation, clock mismatch and latched failure hypotheses.

Commit 352191b3 includes a diagnostic legacy runner explicitly bypassing heartbeat (commit description); it cannot count toward v2 acceptance. Do not choose legacy as the product workaround or continue repeated full boot/packing attempts. Any further startup test needs a bounded assigned task and evidence plan.

## Pointers

- docs/agents/discuss/2026-10-25_0916_placement-structural-integration-g3.md
- 352191b3e73f400e17c2682f0ff296c47a1757d3
- 7a285eb4
