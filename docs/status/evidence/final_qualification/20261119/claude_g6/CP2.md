# CP2 — offline suite 587 (collect → execute → identity)

- Independent collect (production/test_source.py --collect-only -q, OPENBLAS/OMP/MKL=1, subprocess rc0, 1.2s): 587 IDs, exact set equality with R/offline/expected.json (587; old557+26 new CLI/parent+4 lifecycle), zero dupes. A/offline/collection01.json + collect01.log.
- One-shot execution of the same 34 declared files (test_files.json) with --basetemp=A/offline/execute01 --junitxml=A/offline/execute01.xml: ACTUAL subprocess returncode 0 captured in-process (never shell $? / never inferred from JUnit); monotonic endpoints 5639148.894469→5639192.642128, elapsed 43.7s (limit 1200s). A/offline/execution01.json + execute01.log.
- Stdout: "587 passed, 2 warnings, 153 subtests passed in 43.05s".
- JUnit identity mapping (A/offline/identity_verification01.json): classname = declared dotted module + class chain, name = exact declared function tail (verified JUnit emits unmodified names — engineering's earlier ad-hoc path-conversion bug not reproduced). 587/587 testcase elements matched expected-derived tuples: 0 missing, 0 extra, 0 duplicates, 0 failure/error/skip children, 0 nested failure elements; suite tests=740 (587 parents + 153 subtests), failures=0 errors=0 skipped=0. Subtests accounted separately.
- Byte stability after execution: scripts/production 62/62 unchanged; full 2275 source keyset re-hash 0 mismatch (A/cp2_stability.json).
CP2 PASS.
