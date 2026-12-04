# 2026-10-17 -- Hardware retry binding and F0 coverage audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

269c726b adds hardware driver post-pick boundary tests and directed-pi pickup/rotated-place transform coverage. Existing driver guard correctly refuses changed candidate before planning/release, preserves vacuum, and allows a matching rebind or ordinary unbound path. Missing actual attachment refuses planning. No runtime behavior changed. Real recorded detection/prior binds C064_054, and removing it permits validated rebind C076_054; injected result-B/choice-A reaches carry fault10 with only ports.close called, no place or vacuum action. This is recorded-input plus fault-injection evidence, not physical retry execution.

Consolidated clean-revision source test run passes176 tests/79 subtests. F0 requirement-by-requirement behavioral coverage recorded under f0_audit01/coverage.md; F0 automated gate satisfied with explicit fake/native scope limits. F1 original full-geometry recovery/patch authorization, F2 real deployment and full matrix, F3 frozen repeated cycles and performance remain incomplete. Hardware capture question pending. Goal active.

## Pointers

- `/tmp/elfin-placement-prior-g1/src/luggage_planning/test/test_hardware_prior_retry_binding.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/test/test_placement_prior_pick.py`
- `docs/status/evidence/placement_prior/g1/measured_retry_binding01/result.json`
- `docs/status/evidence/placement_prior/g1/f0_audit01/coverage.md`
- `docs/status/evidence/placement_prior/g1/f0_audit01/pytest.log`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
