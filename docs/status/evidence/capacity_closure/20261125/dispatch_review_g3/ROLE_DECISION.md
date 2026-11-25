# Capacity review responsibility correction, 2026-11-25

User instruction: “你就是测试的reviewers。并且自己是eng,进行开发任务”.

Codex serves both engineering and review for this task. Claude executes the
tests and may not issue its own release. The former requirement for a reviewer
independent of implementation is superseded prospectively by this explicit
user instruction. Record `independent_of_implementation=false` and
`reviewer_is_implementer=true`; never present this review as an independent
implementation audit. Historical verdicts and the former dispatch stay intact.

This changes responsibility, not product criteria. Product remains
55b1f13f677c8ebfe023a5fcbd09f87a0a752070. No scored case has started and the
aggregate limit remains 94 boxes, zero scored retries across both dispatches.
Same frozen product, launch, profiles, environment and collectors permit reuse
of the evaluator's completed E0 evidence and fresh E1 rehearsal with explicit
byte identities. Only the dispatch/release policy changes; qualify its actual
CLI before release. No new simulation is necessary to review a role change.
