# Native coverage repair qualification — EVAL generation4

Parent PACKING-SEARCH-20261119; test/claude/glm-5.3, read-only.
Supersedes EVAL generation3 prospectively; retain its FAIL1/3 and all older verdicts.
User authorized this repair and follow-up qualification. Product revision:
b416fe72efa1ea2828612bec0be42b35962a8dd6 plus explicitly archived independent dirty bytes.

## Entry and immutable inputs

Evidence root: docs/status/evidence/packing_native_coverage_repair/20261119/.
Engineering:1221/1221 parent tests,153 subtests,8 native controls,15-package build
exit0/no concurrent changes,283/283 install checks. These are engineering gates,
not a live qualification result. Exact identities and actual dirty source bytes
are in freeze/identity.json,source.tar.gz,dirty.patch,status.z.

Use ONLY this generation's evaluation/commands.json and evaluator_contract.json.
Verify every frozen file before and after; missing/drift stops with evidence,
without editing source/tests/config/tools/install. No scored retry or old output
reuse. Slot ownership/teardown follow .cursor/rules/sim-lifecycle.mdc.

## Procedure, workload, metrics and gates

The complete procedure, four original profiles, aggregation,600s readiness plus
90s cleanup,27000s driver/27600s outer timeouts,300s preparation watchdog, capture
matrix,32GiB/case128GiB campaign bound and20GiB free reserve are inherited exactly
from PACKING_SEARCH_COVERAGE_ACCEPTANCE_20261119.md at9fb6c5bf. Its old product,
freeze/evidence paths and EVAL generation are superseded by this document.

Run the new rehearsal argv, then campaign argv once. Original3 must finish exactly
3/3 with THREE_BOX_PASS, complete capture, no missing artifacts and zero residuals
before seed0/1/2 are launched. Each original mixed profile runs once, cap10;
functional prefix >=3 per case, remaining boxes exploratory. The finite AND
requires every specified prefix to pass; no population reliability/capacity
estimate follows. Startup before scoring consumes no seed. Product/identity/
capture failure stops according to the owner contract; no source repair in scoring.
Run report argv even if campaign incomplete and timing argv for launched cases.

For each box, distinguish nominal placement_attempt, bound admission, actual
candidate_region/native dispatch, local branch and whole-chain attempts. Report
region_opportunity EXHAUSTED/TIME_DEFERRED/ADMITTED_OPPORTUNITY and search_completion
credits/remaining/unattempted regions. These diagnostics are observations, not an
extra arbitrary native-region pass threshold: an early certified solution need
not visit all regions. Never infer native coverage from nominal proposal attempts.

Record prepare/execution/return/observation times and map/contact/admission/scene/
Atlas/local/connection/certification/finalization intervals, incumbent and bounded
improvement; use interval unions and separate unassigned time. Zero samples =>
not_evaluated. Preserve all failures at pipeline boundaries per the inherited dump
matrix and debug-evidence.mdc. Evaluator records suspicious failures without repair.

Execution complete and product pass are separate decisions. Missing mixed cases
after original3 failure remain not_evaluated, and the four-case FAIL stays visible.
