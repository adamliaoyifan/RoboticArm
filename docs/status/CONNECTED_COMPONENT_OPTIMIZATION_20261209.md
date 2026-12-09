# Connected-component optimization

Implementation95901003; isolated install-plan-opt, no main install or simulation. Batched padded-row transition extraction replaces per-row NumPy construction, preserving original adjacent-row interval union, four-neighbor topology, cache keys and scoring. No scipy dependency or policy changes.

22 installed frontier controls pass, including independent flood-fill oracle:512 exhaustive3x3 masks plus30 empty/full/random shape cases; each also checked transposed and strided, with input immutability.

Three alternating A/B prefix pairs:150 candidates,150 scores,165 admissions,3 batches exact equality after excluding only capture-time replay hash. CPU median8.958450→6.589583s (-26.44%,1.36x). MaxRSS637696→639068KiB (+1372KiB,+0.215%); report as small measured increase under user's allowance, not zero-growth acceptance. Whole-request memory and STEP2 promotion remain untested.

Diagnostic cProfile prefix before/after:5586 _components calls, cumulative6.974→1.566s (-77.5%);13242 ranking.key calls7.726→2.256s. Nested times must not be added. Instrumented values are not clean CPU benchmarks and cannot be extrapolated to the full140.49s historical gap. Remaining STEP2 includes full preparation profiling, score reuse, separately proven pruning and deduplicated-only matrix.

Evidence: docs/status/evidence/planning_step1_4/20261209/components/manifest.json and acceptance.json. All finite replays ended; failed earlier resource results retained.
