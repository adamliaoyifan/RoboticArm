# Prefilter workload count correction — 2026-11-27

This corrects the count/independence wording in `REPORT.md` and the original
`2026-11-27_1648_bound-payload-target-prefilter.md` role note. Their original
bytes, the original manifest, replay rows/log, and first failed engineering gate
remain preserved. No workload or verdict was changed or rerun.

| Group | Indexed replay rows | Unique native request/response witnesses | Observed result |
|---|---:|---:|---|
| Declared terminal negatives | 107 | 107 | 107 release collisions rejected |
| Native-valid positives | 19 | 18 | Zero false rejections |
| Additional seed1 negatives | 2 | 2 | Both release collisions rejected |
| Total | 128 | 127 | Original 128 row results retained |

The original phrase “128 independently captured native local requests” was
incorrect. The workload contains **128 indexed local memberships from 127
unique prior native calls**. “19 controls” counts positive memberships;
there are **18 unique prior native-valid witnesses**, not 19 independent calls.
Unique witnesses are not a statistical independence or reliability claim.

## Exact duplicate and its source

`placement_feasibility/20261127/index_inputs.py:99-107` first selects all local
calls under each run's terminal preparation request prefix. It then appends the
first successful local call from that run as `control=True`. In seed1 that call
was already included in the terminal prefix selection.

The duplicate is seed1 `runtime/prepare/00051.cdr.gz` → `00052.cdr.gz`:

- Replay row indices 45 and 63; original index case indices 45 and 93 (all
  zero-based). Original roles are respectively `control=False` and `True`.
- Request SHA256: `26c270c0c86ce1a771171dec15fbcfd594e38cd23563add467ff7aa4626eb2a1`.
- Response SHA256: `d81652c71dd9ec65d2f2468727e7a2ddabcffa9ec8f43260c254d358f57210fd`.
- Same request ID, snapshot ID, model, complete valid native response, two pick
  branches and two place branches. Same request bytes establish identical
  actual scene/geometry/target/ACM, not another geometry sample.
- The original index rows differ only by role. Replay rows differ only in
  measured `elapsed_s`; their verdicts and collision diagnostics agree.

The terminal group is seed0 44 + seed2 63. Seed1's terminal-prefix local calls
contain 16 unique positives and two negatives; appending its first positive
adds a second membership for one of those 16. Seed0 and seed2 each add one
different positive control, giving 18 unique positive witnesses overall.

`count_correction.json` records identities, source hashes, grouping and the
read-only checks. Both duplicate CDR files were decompressed and their raw
hashes matched. No native service, simulator, prefilter replay or large audit
was run. Plan `44596440bf00bef58232c8f0c57556c11317a378` requires the 107
terminal overlaps and zero false rejection of qualified positives; it does not
set a 19-independent-positive minimum. No additional samples were selected to
inflate that count.

## Auditor contract

Use the SHA-bound original input index as the membership authority. The
`kind=local` rows have 128 unique role identities when `control` is included.
The replay deliberately omits `control`; requiring 128 unique request paths
therefore rejects this valid two-role membership.

Compare exact multisets, preserving multiplicity, over:

`(case, request, response, request_sha256, response_sha256, request_id,
expected_terminal_negative, native_positive, native_reason)`.

Derive expected flags from each indexed row: terminal negative means seed0 or
seed2 with `control=False`; positive means native `complete=True` and
`reason=LOCAL_PATHS_VALID`. Validate positive branch witnesses, retain original
raw hash checks, and require duplicate-witness semantic outputs to agree except
elapsed time. Report both membership and unique-witness counts. An added,
removed or substituted duplicate must fail exact multiset comparison; simply
allowing arbitrary duplicates or deleting the repeated row is incorrect.
