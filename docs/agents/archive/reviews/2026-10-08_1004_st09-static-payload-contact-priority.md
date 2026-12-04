# 2026-10-08 -- Static following payload contact priority

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Review based on the reported source/configuration audit; source and installed binaries not independently inspected. Static set_pose attachment without a physical connection excludes the proposed ordinary payload-weight/inertia transmission mechanism for this carrying profile. It does not exclude mechanical contact forces from the static collision body. Earlier weight-based experimental proposals are no longer appropriate.

Prioritize contact observation before gain changes or friction/effort tuning. The carried static body can remain behind the tool and cannot yield dynamically like an attached moving body; whether this caused joint2 lag remains unproven. Comments about penetration and lag are hypotheses for capture02, not measurements. The later generated URDF is not an exact artifact of that run.

If another diagnostic is authorized, reproduce the already certified short transit under the same parameters, recording the exact spawned robot/box collision models, time-aligned tool and box poses, contact body pairs and forces if available, set_pose timing and controller reference/actual. Compare contact onset and pose-follow error with joint2 residual. Absence of a contact message is not proof of no contact unless capture coverage is established. Prefer this bounded motion over another complete n=3 campaign.

Only after contact is observed, consider one narrow non-scored counterfactual suppressing the implicated attachment-interface pair. Do not disable all box collisions, arm-container/placed-cargo collisions or MoveIt payload checking. Diagnostic success under suppression is not production acceptance; camera/arm contact may indicate genuine invalid geometry rather than an allowed attachment interface. Keep release dynamics separate.

The reported plugin parameter-order defect explains the effective gain and common first-order lag but not by itself the selective joint2 plateau. Preserve effective 0.1 for this diagnosis; raising to 0.8 would change the experimental system and may strengthen contact or actuator saturation. Record installed-source identity limitations. Simulation here supports geometric/process validation, not hardware load-capacity claims.

## Pointers

- `docs/agents/reviews/2026-10-08_0955_st09-payload-causality-review.md`
- `docs/agents/reviews/2026-10-08_0940_st09-joint2-tracking-priority.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `docs/status/evidence/two_box_confirm/2026-10-08_reference_capture02/`
