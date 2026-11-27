# 2026-11-27 -- Correct audit selectors and indexed workload memberships

- role: eng
- agent: codex-cleanup-impl
- model: gpt-6
- cli: codex
- status: done

## Summary

The first real engineering gate falsely rejected one requested parametrized
test: its selector ends at the function name, while collection contains the
valid/refused/late parameter instances. The audit now honors exact pytest
collector/parameter boundaries without accepting similar function prefixes.
Explicit parameter selectors match only themselves, including parameter IDs
containing `::`. Collected-versus-executed JUnit identity checks remain exact.

The O2 index intentionally includes one successful seed1 request in both the
terminal-workload and positive-control roles. Replaced the incorrect demand
for 128 unique requests with a SHA-bound exact multiset of declared local
memberships. The audit also checks role uniqueness, complete native positive
results with nonempty pick/place branches, and identical repeated-witness
results except elapsed time. Counts now explicitly report 128 memberships,
127 unique requests, 19 positive memberships and 18 unique positive witnesses.
Original archive rows and original raw request/response SHA verification stay
unchanged. Updated the tool instructions for explicit `freeze.py --gate` and
the new `engineering_gate02.json` attempt path.

## Verification

- First focused selector controls: 16 passed. Full synthetic suite after both
  fixes: 61 passed; a peer-found parameter-ID delimiter edge added two controls,
  and the final suite passes 63 in 0.15 s (`offline_audit_controls07`).
- Read-only checks of existing installed02 artifacts: all 54 requested selectors
  are collected; exact collected/executed identities remain 870. Existing O2
  rows equal the frozen-index multiset with the explicit counts above.
- Peer `prefilter_impl` reviewed the multiset/role/qualification checks and
  supplied the additional explicit-parameter delimiter control. Its original
  evidence count correction is commit `80da9427`.
- The small report harness initially expected two old-selector false negatives;
  the actual list contains one. That assertion failed before report creation;
  the corrected report records the mistake. No product rerun resulted.
- First `engineering_gate.json` and `.log` hashes remain unchanged, recorded in
  `offline_audit_repair07.json`. No product/build/native/live or complete audit
  ran. Root owns the new full audit and freeze after this tool commit.

## Pointers

- `docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/offline_audit.py`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/test_offline_audit.py`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/offline_audit_repair07.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/OFFLINE_AUDIT_TOOL.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/prefilter/REPORT_COUNT_CORRECTION.md`
- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
