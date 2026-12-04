# 2026-10-19 -- Release creep evidence review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed commit 38ef75e36d8ef03f76571b3ee3b11a555ef08e5c and its
gate3_witness/VERDICT.md appendix seven. The written evidence supports
investigating post-contact drift, but does not establish quantitative closure
with r10 or the proposed contact-manifold mechanism. Gate-3 remains FAIL.
No product edit or simulation was performed.

## Findings

- Appendix seven states both 1.5-1.7 mm/s sustained drift and 23 mm over
  57 s. The latter is 0.404 mm/s; the former predicts 85.5-96.9 mm over
  57 s. Reconcile clocks, axes, path length versus displacement, and windows.
- At 1.5-1.7 mm/s a three-second window predicts 4.5-5.1 mm, whereas r10
  records 1 or 5 micrometres. Check actual sample stamps, model identity,
  query freshness, and clock bases before extrapolating across runs.
- The appendix presents 25-28.5 s as matching r10 errors, but does not
  supply independently measured release-to-verify intervals. Dividing the
  error by an assumed speed is not an independent quantitative check.
- Contact presence plus sustained drift does not establish that a changing
  trimesh contact manifold injects horizontal impulses. The recorded first
  contact precedes the stated end of descent; resolve the contacting
  surface/body and normal, not merely the container model name.
- Constant velocity alone does not logically exclude a slope or other
  balanced driving/resisting effects. No corrective option has yet been
  demonstrated; shortening observation can reduce measured error without
  removing continued physical drift.

## Evidence Limits

The cited obs_rel_07/release_window_analysis.json was not found under the
G3 worktree, including its evidence tree; the primary workspace lacks the
occ_owner_b1 directory. This review checks the committed verdict, not the
raw 3374-step trace or contact stream. Preserve and identify the raw artifact
before further attribution. No rerun is needed to reconcile the arithmetic
and existing timestamps.

## Pointers

- `38ef75e36d8ef03f76571b3ee3b11a555ef08e5c`
- `/tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_witness/VERDICT.md:173`
