# 2026-11-19 -- Request-local exact contact reuse

- role: eng
- agent: codex-contact
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: CONTACT
- base_revision: 163db8e80743139ef8f464d86b43d9c3bcee7490
- started_at: 2026-11-19T12:04:24+08:00
- completed_at: 2026-11-19T12:24:47+08:00

## Summary

Request-local cache reuses immutable observed grid geometry, exact-yaw projected
footprints and exact-centre containment. Target-specific ordering, logical
checked-centre budgets and current-query unresolved probes remain unchanged.
Paused multi-contact iterators retain the ordered centre list, current index and
best unknown probe. Progress and final yields report newly checked centres so
resuming does not double-count or restart prior work.

## Requirement

Plan `7ae8f6a51619b4027149c0b85188592ef1fdf284`, O4 CONTACT. Preserve geometric
proposal semantics over holes, edges, tilt and unknown support; compute each
identical predicate once per request; measure lower repeated work and paired
median time without manufacturing suction quality or changing safety geometry.
Root requested a stop callback for interruption between centre checks; interrupted
search reports incomplete status and cannot establish infeasibility.

## Changed

- `src/luggage_planning/luggage_planning/joint_operation/contact_search.py`: exact request-owned cache, model snapshots, immutable arrays and detached computation counters.
- `src/luggage_planning/luggage_planning/joint_operation/candidates.py`: optional `search_cache` and `stop_requested`; proposal functions only. Root commits the shared file with its independent candidate-construction edits.
- `src/luggage_planning/test/test_joint_operation_contact_search.py`: behavioral parity matrix, exact identity/mutation controls, rejected-work interruption/resumption and fixed-work large replay. Cached and uncached arms pause after two rejected centres, remain paused for one explicit zero-work yield, then resume six distinct remaining centres with no geometry rebind.

## Verification

- `scripts/production/run.sh` with source package and perception test paths prepended to `PYTHONPATH`, `/usr/bin/python3 -m pytest -q src/luggage_planning/test/test_joint_operation_contact_search.py src/luggage_planning/test/test_joint_operation_contact_recovery.py src/luggage_planning/test/test_joint_operation_candidates.py src/luggage_planning/test/test_joint_operation_observation.py`: 79 passed, zero failed/errors/skips. Exact collection retained.
- `bash docs/status/evidence/packing_search_optimization/20261119/O4/replay.sh <fresh-output-directory>` repeats focused tests and synthetic 600x600 fixed-work replay. Three alternating paired repetitions, eight scans each: identical proposals and 32 logical checks; 4 actual containment computations and 28 hits. Median uncached 0.443295 s, cached 0.292932 s, ratio 0.660807. Finite workload result, not a live success-rate estimate.
- `scripts/production/run.sh` with source package paths, `/usr/bin/python3 docs/status/evidence/packing_search_optimization/20261119/O4/replay_gen8.py docs/status/evidence/final_qualification/20261119/claude_g8/capacity-1/runtime/prepare src/luggage_description/config/suction_contact_model.yaml <fresh-output-directory>`: all 82 archived requested containment outputs identical, 8 unique predicates. Actual domain 145x98; supplied model file SHA256 equals the archived model identity. Three alternating pairs: median 0.013746 s versus 0.003088 s, ratio 0.224642. Original compressed inputs and exact model bytes retained.
- Historical full proposal ordering: `not_evaluated`; archived frozen query requests omit the original target/hint and ordering inputs. The historical replay above measures only the exact retained predicates.
- Initial test fixture mutation attempted tuple item assignment: 1 failed / 78 passed; corrected to attribute replacement and rerun. No production failure was observed.
- No simulation, motion or production scoring performed.
- Resumable scan follow-up reran the same suite: 79 passed in 1.63 s, zero failed/errors/skips (`tests_resumable.txt`). Repeated the large fixed-work benchmark after this behavior change: median 0.449556 s uncached versus 0.292703 s cached, ratio 0.651094 (`large_replay_resumable/summary.json`).
- CONTACT-scoped `git diff --check`: pass. Global check retains pre-existing blank EOF findings in `docs/agents/discuss/2026-11-18_1201_post-refactor-acceptance-claude-g2.md:78` and `docs/agents/discuss/2026-11-18_1357_post-refactor-acceptance-claude-g3.md:87`. Initial `scripts/check_agent_contract.sh` found the parent's review note `docs/agents/reviews/2026-11-19_1201_packing-search-okr.md` missing a valid `status` field; owner notified. Closure rerun passed `scripts/check_agent_contract.sh`; the two pre-existing global whitespace findings remain, while CONTACT-scoped diff checks pass.

## Result

Pass at `f023140946e6967c28db5886f69c4cea7bc3183b`. Cache/tests/evidence commits are `56253882`
and `da367321`; this passing revision includes the root-owned combined
`candidates.py` commit. Root additionally reports 91 focused checks and a prior
125 integration checks passing. CONTACT lifecycle closed through
`scripts/agent_complete.sh`; no source edits or simulation performed during closure.

## Pointers

- `docs/plans/PACKING_SEARCH_OPTIMIZATION_20261119.md`
- `docs/agents/discuss/2026-11-19_1203_packing-search-contact.md`
- `docs/status/evidence/packing_search_optimization/20261119/O4/`
