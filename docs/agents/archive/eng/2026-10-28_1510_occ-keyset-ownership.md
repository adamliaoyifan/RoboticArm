# 2026-10-28 -- KeySet ownership transfer and KeyRay reuse

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

`collect()` now writes into the caller-owned `OccupancyScan`. The linked worker has no `std::tr1::_Hashtable` copy constructor. `KeyRay` is constructed once per frame and `computeRayKeys()` still resets it. Surface scanning was not changed. The change is in the worktree at base `c5e9d5b` and is not committed.

`observer_keyset_checks` passed, including full free/hit equality and the multi-frame log-odds sequence. The same four O5 loads, one Off/Detailed window each, 3 warm plus 30 scored, had 33/33 matching probability-tree SHA-256 values and zero mismatches. Active-visit and duplicate-insert counts match the previous Detailed rep0.

On Detailed, the median return gap (`preparation_ms` minus `ray_preparation`) fell from 161–233 ms to 0.001 ms. The median tail after fusion rose from about 65/86 ms to 128/176 ms; that interval still contains the one remaining KeySet destructor and was not split by object. Off integrate median is about 756–762 ms at 30k and 1629–1739 ms at 100k. These single windows still miss the 30k gate. The two 100k windows are under P95 2000 and max 5000; that is not a three-rep campaign pass.

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_keyset_return_fix_20261028/product.diff`
- `docs/status/evidence/occ_owner_b1/occ_keyset_return_fix_20261028/measure.log`
- `docs/status/evidence/occ_owner_b1/occ_keyset_return_fix_20261028/derived_intervals.json`
- `/tmp/elfin-occ-octomap-perf-cursor-g1`
