# Capacity closure dispatch revision 3, unchanged product generation 2

The full workload, safety, metrics, stopping, capture and resource obligations
in `../dispatch/CONTRACT.md` remain effective, with the following explicit
prospective replacements. This document takes precedence for responsibility,
paths and evidence reuse. The evaluator remains test/claude/glm-5.3.

1. `ROLE_DECISION.md` records the user's role assignment: Codex is both eng and
   reviewer. Claude does not issue release. The release states
   authority_role=reviews, reviewer_agent=codex, reviewer_is_implementer=true,
   independent_of_implementation=false, evaluator_may_issue_release=false,
   scope=current-policy-capacity-g3. Bind authority_basis_sha256 to that file.
   This is not independent implementation review.
2. Use this directory's dispatch_bundle.json and its exact command arrays.
   New scored outputs go into claude_eval_g3. Product and all five scenario
   inputs are unchanged. The previous dispatch is superseded; the aggregate
   allowance is still 94 boxes with zero scored retries, not a renewed budget.
3. The previous evaluator audit is malformed JSON and stays untouched. Use
   the new reviewer-generated offline_review.json, with exact hashes, complete
   test IDs and retained original audit provenance. Do not call it a fresh
   evaluator run. The intermediate-arm native positive/negative controls fill
   the actual full-arm scope gap; entry guard tests alone did not do so.
4. Reuse the evaluator's completed zero-score STARTUP_READY rehearsal only
   after the archived product/profile/launch/collector identities are verified.
   The release binds its original summary, identity and manifest. Do not run
   commands.rehearsal again or overwrite it. No runtime input changed.
5. Evaluator first runs commands.verify then commands.live_check, exit 0;
   inspects the authority change, offline review and added native/control
   evidence. Then continues E2 -> E3 -> resource checkpoint -> E4 using the
   existing acceptance criteria. No test/threshold/product edits. At every
   case boundary preserve exact bytes and report deficits, not inferred passes.

Every completed box must include placement verification and return. E2/E3
remain functional AND gates over one/three units, not population reliability
estimates. E4 reports measured successful prefixes for fixed seeds; it does
not claim global physical capacity. Mechanisms without samples remain
not_evaluated. The resource bounds and per-case 60s monitoring obligation
are unchanged.
