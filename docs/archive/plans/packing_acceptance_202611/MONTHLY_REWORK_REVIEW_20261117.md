# Monthly defect and rework review, 2026-11-17

User-authorized retrospective and prevention implementation. Window:
2026-10-17T00:00:00+08:00 through the frozen collection time recorded in
`docs/status/evidence/monthly_rework_review/20261117/scope.json`.

## Scope and ownership

One owner, eng/codex/gpt-6, completes review, implementation and verification.
Review all locally visible commit subjects in the window, indexed dated task,
review and status documents, then inspect primary records and relevant diffs
for recurring mechanisms. Preserve input inventories before editing. Distinguish
bugs, harness defects, evidence gaps, requirement changes and normal exploration.
Do not infer incident counts, rollback counts, success rates or engineer-hours
from keyword hits or generation numbers. Missing private chats/deleted artifacts
are an explicit coverage limitation.

No simulation, hardware motion, production packing policy changes or unrelated
dirty-file repairs. Preserve other workers' modifications; commit only this
task's paths. The user's requested report and preventative implementation are
authorized; no additional review gate applies to these non-motion changes.

## Deliverables

- A Chinese report with a case ledger, direct sources, recurring causal chains,
  competing explanations/limits, and prevention owners/checks.
- Machine-readable scope, inventories and case/root-cause/prevention links under
  the existing evidence tree; no raw evidence under docs/agents.
- Minimal project rules and a repository-local skill that reuse existing runtime
  parity, capture and judging tools. Avoid duplicating existing frozen geometry,
  safety, lifecycle and evidence requirements.
- A focused offline check for a demonstrated residual gap, with healthy and
  adversarial fixtures using its real CLI. Its reported scope must match what
  it actually validates; no robot or statistical reliability claim.

## Acceptance and procedure

1. Record exact HEAD, all-ref commit inventory, local-time window, dirty state
   and document discovery rules. Every factual case has a readable primary
   source or exact commit; every claimed common mechanism names at least two
   independent cases. Inventory counts reconcile exactly with saved JSON.
2. Separate direct observations, source-established mechanisms and hypotheses.
   Explicitly account for restores/rollback evidence and intentional requirement
   changes. Missing effort/timing data remains unmeasured.
3. Each implemented prevention names the historical failure it would detect,
   its invocation/integration point and limitations. Existing tools remain the
   authority for product-specific semantics.
4. Run focused Python/CLI tests once after the coherent edit. All healthy
   fixtures must accept; each missing-input, changed-input, vacuous-coverage,
   contradictory-verdict and wrong-identity fixture must reject or return
   not_evaluated as declared. This is an AND over deterministic fixtures, not a
   sampled per-operation success-rate gate. Minimum sample count is one per
   named fixture; an unexecuted fixture is not_evaluated.
5. Validate the skill with skill-creator's quick_validate.py and inspect its
   paths. Run git diff --check and scripts/check_agent_contract.sh; preserve
   every pre-existing failure separately from new failures. No global document
   compliance claim unless the full checker passes.
6. Commit the final implementation/report, record exact tests and remaining
   limitations in the task Result and role note, and close with agent_complete.sh.

Commands and exact fixture assertions are recorded in the report and test log
once the residual gap is selected from direct historical evidence. No scored
units are involved; offline development probes do not consume a product budget.
