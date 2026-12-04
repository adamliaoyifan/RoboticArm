# 2026-11-25 -- Capacity acceptance role correction and release

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User explicitly assigns this Codex agent both eng and reviewer responsibilities.
The earlier independent-implementation reviewer requirement caused an avoidable
handoff stall and is superseded prospectively. Claude remains the evaluator and
cannot self-release. Product 55b1f13f677c8ebfe023a5fcbd09f87a0a752070 is unchanged.
Dispatch revision 3 records reviewer_is_implementer=true and
independent_of_implementation=false. No independence is claimed.

Reviewed the retained engineering/evaluator artifacts, exact test IDs and byte
identities. Old evaluator audit is invalid JSON and contains abbreviated hashes;
it stays untouched. New offline_review.json records the reviewer's own checks,
full hashes and attribution. Full-arm refusal was a real coverage gap: the old
native fixture had collision geometry only on the tool. New qualified native
controls add an intermediate arm3 body, demonstrate six-leg success and then
retreat refusal with tool/payload clear. Both pass, native exit0, worker joined,
four raw CDR artifacts retained. This is a fixture mechanism check, not deployment
geometry qualification.

## Acceptance

- 395 complete normalized collected IDs equal JUnit execution IDs in order;
  zero failures/errors/skips; 143 modules exclusively in the frozen install.
- Installed checks 300/300. Prior native safety3 and IK caller-terminal records
  verified by their full CDR hashes; not represented as newly rerun tests.
- Added native arm-body controls 2/2. Revised official gate CLI controls17/17,
  including evaluator self-release, false independence, wrong authority hash,
  bundle drift and prior capture/timing negative controls.
- Original 7069 protected identities verified; prior evaluator rehearsal2274
  identities verified. Same product, profiles and runtime/collector inputs:
  reuse its STARTUP_READY, scored0, complete capture and zero-residual result.
- New bundle SHA dd288a530639c1d5e2e705a2c0bfe6ccb8de4ea347fccc0a03db8345ae210cf4,
  7128 protected inputs. Actual live_check exit0. Release SHA
  71948ad18042a70ee357e97354cf777f59d4c5b130595b2fa3c76930f20a750e.

## Subtasks

Claude continues the same CAPACITY-ACCEPTANCE lineage under the replacement
generation: verify new release, coverage1 once, original3 once, resource check,
then seed0/1/2 up to30 each. Combined limit remains94; scored retries0. All case
criteria, timing, capture and resource stops remain unchanged. Product and
capacity are still not_evaluated until execution. Engineering handles concrete
failures and reviews results; no separate independent-review wait remains.

## Risks

Two engineering tooling errors are preserved: first native invocation used a
relative test path after run.sh changed cwd (exit4, no tests/RPC); audit script
first expected nonexistent install.failures instead of checking all300 entries
(KeyError, no release). Fixed before dispatch without relaxing assertions;
native second invocation2/2 and corrected audit pass. The unissued initial
freeze draft and original failed script/log remain in dispatch_review_g3_draft01.
Live success and capacity remain unmeasured; release is permission to test.

## Pointers

- `docs/status/evidence/capacity_closure/20261125/dispatch_review_g3/ROLE_DECISION.md`
- `docs/status/evidence/capacity_closure/20261125/dispatch_review_g3/CONTRACT.md`
- `docs/status/evidence/capacity_closure/20261125/dispatch_review_g3/offline_review.json`
- `docs/status/evidence/capacity_closure/20261125/dispatch_review_g3/reviews_live_release.json`
- `docs/status/evidence/capacity_closure/20261125/review_role_alignment/`
- `docs/status/evidence/capacity_closure/20261125/review_release_checks/`
