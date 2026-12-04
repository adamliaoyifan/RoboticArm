# 2026-10-07 -- Confirmation gate review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Review of implementation report only; code and artifacts not independently inspected. No dispatch, code change or simulation.

The mapper is an appropriate owner of confirmation state and real acquisition stamps. Opt-in migration is acceptable only with explicit scope: the legacy default still stamps commits and does not implement the new confirmation contract. The actual two-box launch must behaviourally prove the gate is enabled.

Blocking contract gap: any successful integration clears pending, while coverage is checked later in one driver. This can expose a confirmed surface before that driver rejects an irrelevant view. Confirmation must require evidence covering the affected region, acquired after the change (and relevant settling), and belonging to the current change generation. A pre-change or in-flight integration must not clear a later pending event. The driver may evaluate coverage but its result must be part of the authoritative confirmation transition, not merely an after-the-fact stop.

One boolean can represent the public pending status, but cannot alone distinguish concurrent change generations. Add or reuse a change revision/token so multiple changes and asynchronous integrations cannot erase each other's invalidations. Unrelated-region observations must not confirm an insertion, removal or changed container pose. Disturbance/cargo-edit invalidations from the agreed policy were not covered in the report and need explicit verification.

Production fallback that skips the admission gate when a revalidator lacks policy is not justified by incomplete test fakes. Fix fixture interfaces or provide explicit validated production configuration; missing required policy must not silently bypass safety admission. Missing budget telemetry should be distinguishable from a real zero budget.

Required focused coverage before online: irrelevant-view success retains pending; pre-change and in-flight frames retain pending; two changes with an integration for only the first retain pending; adequate current-generation coverage clears it; producer refuses pending maps; missing policy does not silently bypass the gate; actual rehearsal configuration enables confirmation. Run the new map acceptance rows independently because the pre-existing attachment failure currently prevents their execution.

No online two-box or n=3 acceptance is claimed. Installation by manual copying needs a reproducible build/install verification and exact source revision/dirty-state manifest before evaluating a frozen candidate.

## Pointers

- `docs/agents/reviews/2026-10-07_1015_st09-freshness-versus-scene-validity.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `docs/architecture/placement.md`
- Reported changed modules: `src/luggage_gazebo/launch/sim_world.launch.py`, `scripts/frame_migration_st09_rehearsal.py`, `route_producer.py`, `cargo_map_integrate_eval_driver.py`.
