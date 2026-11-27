# Offline engineering audit tool

`offline_audit.py` is a read-only, two-stage qualification tool. It is separate
from the tested product and does not start ROS nodes, Gazebo, a scene probe, or a
scored trial. Its seven named checks are required; missing artifacts and partial
performance campaigns fail. A producer's `passed` or `pass_gate` flag alone never
satisfies a numerical or identity check.

## Invocation order

Freeze this script and finish the isolated production build, installation checks,
installed test run, all five timing pairs, and corpus collision controls first.
Then run from the primary workspace:

```bash
python3 docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/offline_audit.py \
  --workspace /tmp/elfin-capacity-geometry-20261127 \
  --output docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/engineering_gate02.json
```

The output is `capacity-geometry-engineering-gate-v1`, with `passed`, named
`checks`, exact isolated `product_revision`, `workspace`, current `inputs` hashes,
and explicit scope. `contract/freeze.py` must accept this gate and protect the gate
plus all its current inputs before generating the dispatch bundle. The first
`engineering_gate.json` and log remain the failed attempt. Select the completed
replacement explicitly when freezing:

```bash
python3 docs/status/evidence/capacity_geometry_efficiency/20261127/contract/freeze.py \
  --gate docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/engineering_gate02.json
```

After freeze:

```bash
python3 docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/offline_audit.py \
  --bundle docs/status/evidence/capacity_geometry_efficiency/20261127/contract/dispatch_bundle.json \
  --gate docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/engineering_gate02.json \
  --output docs/status/evidence/capacity_geometry_efficiency/20261127/engineering/offline_audit.json
```

The second phase writes `capacity-geometry-offline-audit-v1`, binds exact bundle and
gate SHA256, rechecks their protected current inputs and isolated revision, and
never rewrites the engineering gate. Existing output paths are refused. A failed
attempt writes its reasons and returns nonzero; use a new output filename for any
replacement attempt.

## Required checks

| Check | Direct observation and gate |
|---|---|
| `isolated_build` | Clean isolated HEAD equals build02 revision; exit zero; source_before equals source_after; every recorded source SHA still matches; production non-symlink install configuration. |
| `installed_artifact` | install02's individual checks complete; exact isolated prefix; concrete installed paths/hashes and resources rechecked. |
| `installed_tests` | Collected node identities exactly equal executed JUnit identities; zero failures/errors/skips; all observed product modules resolve inside isolated install and equal current source bytes; requested file/class/function selectors must collect descendants or exact parameter cases without matching similar name prefixes. |
| `layout_replay` | Exact nine case/box decisions, 84 certificates, 18 incumbent vectors of 13 named fields; each timing CID/order and incumbent score checked; all replay input hashes verified; current scorer/selector match isolated bytes. |
| `geometry_prefilter` | Exact frozen-index multiset of 128 memberships / 127 unique requests, 107 release-overlap negatives rejected, 19 positive memberships / 18 unique native positives accepted; repeated witness results agree except elapsed time. Positive index witnesses require complete native results and nonempty pick/place branches. Zero additional native/simulator work; current implementation bytes and original request/response raw SHA verified. |
| `scene_cache_performance` | Ten alternating runs, five pairs, each with 14,459 exact request/scene identities; original archived request bytes and budget-bearing manifest bound. Sum decode/build/lookup per run, then compare medians: reduction at least 20%; median request P95 ratio at most 1. Each row RSS at most 512 MiB; new retained scenes at most one. Summary case metrics, outcomes and resources are recomputed. |
| `scene_cache_collision_controls` | All 14,459 corpus seed-state collision booleans agree, with exact request/scene identities. Independently check the 530/530 synthetic comparison log and ten service control rows, including positive, identity/limits/collision negative, warm validation and eight concurrent queries. |

Historical performance source commit `4dc7b231` need not equal the final isolated
HEAD. The four runtime source files and production CMake prefix must match the
recorded product identity exactly; benchmark and corpus harness bytes are also
bound. Test-only additions after `if(BUILD_TESTING)` do not change the product
CMake prefix identity.

O1's static spatial geometry update is explicitly `not_evaluated`. A passing
engineering gate covers its installed temporal-evidence regression, and does not
claim model shrinking or completion of that spatial objective. Layout replay does
not establish physical capacity, a counterfactual prefix, throughput or reliability.
The offline audit does not authorize a live evaluation.

## Historical evidence and current protection

At the engineering phase, historical request/response files are read and verified
against stored and/or decompressed SHA256. They are recorded in
`historical_inputs`, `historical_input_count`, and `historical_input_bytes`, sealed
by the gate's own SHA. This is a qualification-time identity record, not continuous
drift detection of historical originals. A later historical replay must reverify
its original inputs before use.

The initially measured historical set is about 29,409 distinct paths and
2,164,033,351 bytes, before separating the few current replay-tool files. The
live campaign does not consume those old CDR files, so they are not recursively
added to `protected_files` or rehashed before every new case. Current product,
installed modules, build/install/test receipts, new result JSON, benchmark rows,
corpus/request lists, model, tools and qualification manifests remain in `inputs`
and are protected and rechecked. The root owner explicitly approved this boundary.

## Synthetic validation

Focused controls exercise healthy paths and missing rows/pairs, wrong request or
scene identity, resource excess, nonfinite timing, insufficient speedup, P95
regression, test collection/execution drift, skipped tests, O2 false rejection or
missed collision, partial/mismatched layout scores, collision mismatch, warm-path
and concurrency failures, source drift, missing gate protection, wrong revision,
overclaimed O1 scope, and missing required checks. Historical stored/raw SHA
mismatch refuses qualification even though historical files are excluded from
later live protection.

These are small synthetic controls of the judge's behavior. They do not constitute
a run of the real engineering gate or its unfinished performance corpus. Real gate
execution belongs to the root task after isolated build and all required evidence
finish. Test artifacts and final counts are recorded in the companion control
manifest and JUnit log.
