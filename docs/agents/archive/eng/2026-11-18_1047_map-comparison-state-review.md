# 2026-11-18 -- Map comparison names and detector state explanation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PROJECT-COMPREHENSION-20261118
- subtask: MAP-NAMING-STATE-REVIEW
- base_revision: 5282f166d204a3f2ef3adc1d4ec0da32651519bc
- started_at: 2026-11-18T10:31:23+08:00
- completed_at: 2026-11-18T10:47:41+08:00

## Summary

Retained module structure. Renamed the two distinct map comparisons, clarified
their contracts and aligned README text. Classified all 93 detector attribute
names and distinguished state transitions, admission, alignment and diagnostics.

## Requirement

- Follow `docs/plans/MAP_COMPARISON_NAMING_STATE_REVIEW_20261118.md` at
  `68dba9afbfcd3202599dd244141606da4707b0b3`.
- Preserve runtime logic, comparison fields, wire/evidence keys, detector policy
  and file ownership. Explain branch counts without treating them as state counts.

## Changed

- `src/luggage_mapping/`: comparison definitions, source consumers, focused tests
  and README contract table.
- `src/luggage_planning/`, `src/luggage_perception/test/test_grid_g_snapshot_port.py`,
  `src/luggage_packing/scripts/placement_planner_node.py`: explicit imports/calls.
- `docs/README.md`: link to the map comparison contract.
- `docs/status/reviews/MAP_COMPARISON_STATE_REVIEW_20261118.md`: source-bound answer.
- `docs/status/evidence/map_comparison_state_review/20261118/`: archived inputs,
  initial failure artifacts, classification, baseline/after tests and AST proof.

## Verification

- `scripts/production/run.sh /usr/bin/python3 docs/status/evidence/map_comparison_state_review/20261118/run_tests.py before`:
  257 pass, 2 existing fixture failures. Preserved before changing the fixture;
  `object.__new__` omitted constructor default `static_environment=False`.
- Same runner with `baseline` and `after`: 259 pass each, zero skips; same test
  identities/outcomes. Fixture repair adds only that default assignment.
- `python3 docs/status/evidence/map_comparison_state_review/20261118/verify.py`:
  pass; 12 reversed-rename ASTs identical, detector hash unchanged, 93 attributes
  classified exactly once, no old callable symbols, local README links valid.
- `bash scripts/check_agent_contract.sh`: pass.
- `git diff --cached --check`: pass after preserving raw logs/XML in an archive
  and removing trailing whitespace only from their readable copies.
- Native-owner tests: not run; import/call migration verified by AST only.
- Simulation, hardware, installed-byte and whole-chain qualification: not run;
  outside this naming-only task. No runtime behaviour improvement claimed.

## Result

- pass at `c044f7f68bfe2739d339611f463deb600c12733a` (implementation and durable evidence).
- Eight primary-purpose groups total 93. The class directly creates zero ROS
  clients; component internals were not audited. 183 if statements are syntax
  counts, not a count of state-machine guards or evidence of excess defence.

## Pointers

- `docs/agents/discuss/2026-11-18_1030_map-comparison-state-review.md`
- `docs/status/reviews/MAP_COMPARISON_STATE_REVIEW_20261118.md`
- `docs/status/evidence/map_comparison_state_review/20261118/verification.json`
