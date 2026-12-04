# Final bounded balanced-aim comparison

Generation7, eng/codex/gpt-6; PACKING-SEARCH-20261119 / ADMISSION-ROOT-REPAIR;
base23822df24c06e14bfdaa1f590e2b0822d5b16135. Original deadline
2026-11-22T07:55:05+08:00 unchanged. Diagnostic only; no runtime change,
simulator, physical action, map update or scored unit. Do not extend this matrix
after seeing its result within this plan.

## Fixed intents and data

Reuse the calibrated opening C,n,h,v,W,H, full-framing distance D, actual
CameraInfo, original measured seed and expanded robot. Baseline is sealed reuse.
Exactly four new candidates, one local refinement each:

1. origin C+n*D/2+h*W/4, aim C.
2. same origin, aim C-v*H/8.
3. origin C+n*D/2, aim C.
4. same centred origin, aim C-v*H/8.

No other seed or aim angle. Record corner framing losses explicitly. Refinement
uses actual bounds and independent FK residual<=1e-6m/rad; nonconvergence does
not prove unreachability. Predicted geometry follows each candidate's FK.

Use the same source-bound own meshes and public furniture, official Mid-360S
FOV and distinct sensor origins. Reuse exact240/4350/453 keys and the actual
pre-view snapshot from generation6. No future box, historical witness-specific
runtime rule, simulator entity or physics mesh. Unknown and margins unchanged.

## Controls, metrics and native decision

Freeze camera matrix and hash after4 refinements. Qualify all converged new
poses' conservative AABB prefilter masks versus unfiltered triangles over the
original693 camera targets before the larger-domain phase. Reuse baseline and
analytic qualifications by equal helper/model identities. Save exact per-sensor,
union, unknown-conditional masks and per-height gains/losses; do not conflate
full-domain visibility with potentially visible current unknown cells.

A candidate may advance to native only if its predicted union sees>124 of228
currently unknown floor targets and>=3417 of4152 currently unknown volume
targets (the exact frozen baseline). These are finite comparative criteria,
not production coverage, detection or reliability thresholds. Counts need not
be set dominance; preserve every loss/gain mask for later policy review.
Rank eligible cells by unknown-floor count, unknown-volume count, measured-start
joint travel and fixed matrix order. Freeze this ranking and all input hashes
before native work. At most top2 improving candidates, one private full-scene
10s request each with original unknown-interior guard. Require success=true and
complete=true. Reuse previous healthy/collision controls only after actual
request scene fields/bytes, executable/model/parameters and stable ELF/file
identity checks; DDS shared-memory data remains separately recorded. Timeout
is unknown; no retry, controller, action or simulator.

If none meets the paired criteria, retain default and record the measured
single-view tradeoff and stage-aware observation requirements. Do not silently
relax the criteria or spend another pose grid. If positive, a runtime change
still requires an explicit maintainable selection policy, available-input
ownership, bounded CPU/IK allowance and actual safety gates. No historical
joint vector or hardcoded deployment target may enter product code.

## Resources and output

4 new local refinements,at most2 native plan requests,0 acquisitions/admission/
motion/scoring.2 owned processes,2GiB target RSS,1GiB evidence,20min/static
stage and90s/native command. Save scripts, exact commands/failed attempts,
identity-bound per-cell masks, matrix/native freezes, raw requests/responses,
timings, report, seal and role note under
docs/status/evidence/packing_admission_repair/20261122/balanced_view_followup/.
Verify earlier seals read-only. Resource deviations and historical verdicts
remain unchanged. One trial per cell supplies no reliability estimate.
