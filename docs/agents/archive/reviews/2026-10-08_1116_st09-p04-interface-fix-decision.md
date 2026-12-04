# 2026-10-08 -- P04 attachment interface repair decision

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Review of reported matched p04-removal comparison; no raw artifact or implementation audit. Joint2 maximum transit error fell from 0.073 to 0.014 rad, above-0.03 samples from 97 to zero, with unchanged traverse error. This supports p04/static-follow-box contact as a causal contributor in this tested motion, sufficient to prioritize a repair. It does not certify the unavailable Run08 long motion or every joint tracking condition. Product remains unfixed.

Preferred repair: retain p04 geometry and apply a physics-only, attachment-lifecycle-scoped exclusion between p04 and the currently attached box. Verify actual backend support before implementation; a category bitmask that also suppresses p04/environment or payload/other-arm contacts is not equivalent. Keep MoveIt collision geometry and certification unchanged. If exact pair exclusion is unavailable, report that boundary rather than silently deleting geometry or broadening masks; follow-method changes require a separate bounded decision.

Scope the exclusion by unique box identity and attachment generation. Enable it at attachment and remove it when attachment ends, box identity changes, or the session resets. The released dynamic box must have normal collision behavior. Capture the physical filter state and corresponding attach/detach transitions. Atomic lifecycle handling is needed so a stale exclusion cannot affect the next box. Do not change gains, tolerances, waiting or general box collisions in this repair.

Behavioural verification: only intended carried interface pair is excluded; unattached/previous boxes, container, other robot links and remaining suction shapes retain their collision configuration; detach/release/reset restore baseline. Use real backend behavior where possible, not source-text assertions or only planning-scene ACM tests.

Focused non-scored regression should reuse the matched short transit with full p04 geometry restored and pair filtering active. Report the same joint2 max/RMS, above-0.03 samples, contact pairs, reference trajectory and follow error, plus release transitions. The 0.03 statistic remains a diagnostic comparator, not a replacement for the unchanged 0.01 start gate or a global tracking safety threshold. After this repair is committed, installed and locally verified, return to the n=3 workflow rather than expanding servo calibration.

## Pointers

- `docs/agents/eng/2026-10-08_1115_p04-collision-contrast.md`
- `docs/status/evidence/two_box_confirm/2026-10-08_panel_p04_off01/`
- `docs/agents/reviews/2026-10-08_1053_st09-contact-counterfactual.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
