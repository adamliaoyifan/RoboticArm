# 2026-10-28 -- Freeze occupancy scan ownership

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Accepted the return-fix review limits and froze the patch at `f6fca3e5bccf4abf8678dc1fc605cbfa2480b8ae` on `agent/test/occ-octomap-perf-measure-g1`. `collect()` overwrites the caller-owned scan; a failure may leave a partial result and that result is not applied. `observer_keyset_checks` passed, including reuse of one scan across two inputs with profiling Detailed then Off, and a valid prefix followed by an out-of-key endpoint. No measurement was rerun.

The earlier four-window Off numbers stand, with these limits. The 0-box 30k Detailed/Off P95 ratio is about 1.199, so that window's nested times are mechanism-only. This run used `surface=false` and the previous archive used `surface=true`, so the timing delta is not isolated to the two fixes and the larger tail is not assigned to one object. Those windows were launched with product identity `c5e9d5b`; later runs bind `f6fca3e5` or an explicit patch digest. 30k still fails. 100k passes only those two integrate windows. Surface and full product acceptance remain open.

## Pointers

- `f6fca3e5bccf4abf8678dc1fc605cbfa2480b8ae`
- `docs/agents/eng/2026-10-28_0100_occ-keyset-cause-review.md`
- `docs/status/evidence/occ_owner_b1/occ_keyset_return_fix_20261028/measure.log`
