# 2026-11-21 -- G11 direct connection acceptance EVAL g11

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- revision: 2ec2adb9dec8e15d441216e1e5ae19ef4bcd3822
- generation: 11
- plan_revision: 0416e8fb61a0c593ab8d4deaa684b5cd0fc37b81
- started_at: 2026-11-21T16:12:48+08:00
- completed_at: 2026-11-21T17:00:00+08:00

## Summary

Read-only g11. CP0 7525/7525, CP1 684+286, CP2 STARTUP_READY. coverage1
refused at prepare in 54.7s — one stage EARLIER than g10, at candidate
admission: zero local checks, zero connection calls (the G11
direct-connection repair was never exercised). Decisive accounting from
the prepare response: 22 poses / 11 positions all attempted, 352/352
branches admission_refused — release_envelope_outside_hull x640 +
release_envelope_volume_unknown x64 (slot-level). Quality gates healthy
(88/88 proposals, 44/44 batches, 0 refusals); floor streams EXHAUSTED;
observation_deficiency NOT_ESTABLISHED. The suction_top_domain
identity-mismatch stream is constant across g9/g10/g11 and not the cause.
Reading: the campaign's FIRST correct-refusal stop — conservative
admission is working; at the 11 enumerated floor positions no release
envelope fits inside the hull + observed volume. This is the usable-space
question arriving at the admission boundary (3,121 free columns measured
by LiDAR, but the conservative release envelope needs more). Capture
gates green (window PASS, capture complete, timing complete). original3
not_evaluated. 4.8GiB preserved; 0 residuals; 7525 pre+post zero drift.

## Requirement

Q-20261121-3 EVAL gen11 per
docs/plans/G11_DIRECT_CONNECTION_ACCEPTANCE_20261121.md.

## Pointers

- docs/status/evidence/g11_connection_repair/20261121/claude_eval/REPORT.md
- Thread: docs/agents/discuss/2026-11-21_1451_g11-direct-connection-claude.md

## Pitfalls hit

- The prepare response CDR embeds a complete preparation_search_evidence +
  candidate_accounting JSON — decode it before guessing which native stage
  failed; zero local_request entries already tells you admission never
  passed.
- Slot-level refusal counts (640+64) exceed branch counts (352): the
  accounting reports per-slot reasons across headings/seeds — histogram the
  reason strings, don't equate counts.
