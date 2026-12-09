# FA2 preference proof before binding

Generation 4 at `bafc256a` remains a frozen, unaccepted experiment. Its seed 1 B response reports 678,385 candidate-geometry calls taking 170.835 s, versus 360 binding admissions; sampled process-group RSS is 7212.043 MiB. These nested timings are not added to total wall time.

The admitted-target generator constructed a bound candidate before checking its grasp-independent layout prefix. This change moves the existing strict prefix proof before binding, retaining the post-binding check as defense in depth. Equal prefixes and missing incumbent remain eligible. Unsupported orientations keep the previous path. No safety check is bypassed for a candidate eligible to become a solution. Raw visits, cancellation checks, deadlines and the improvement window are unchanged. Generator seed bindings remain necessary for attachment-dependent proposals.

The exact world/container pose roundtrip is memoized within one request with a 4096-entry LRU keyed by exact immutable pose. This cache stores only the two nominal preference fields, never admission, an incumbent decision, a scene or a collision result. The frame and ranking are fixed by the enclosing request. Stable candidate IDs do not affect these fields.

A focused behavioral control injects nine rejected nominal proposals, observes the actual admitted-target binding boundary, and confirms no geometry construction for those rejections while later eligible targets still reach six native attempts. Seed-generator bindings are outside that assertion. The initial control incorrectly used a legacy/priority configuration and then treated generator-seed bindings as rejected-target bindings; those test failures are retained, not product acceptance runs.

Focused source controls: 16 passed. Isolated installed full regression: 3253 passed, 366 skipped, 157 subtests passed; all 20 failures match the existing baseline, zero added failures. Full native resource/performance acceptance is pending; do not promote this change or claim a speedup. Main generation 4 source/install and production defaults are untouched.
