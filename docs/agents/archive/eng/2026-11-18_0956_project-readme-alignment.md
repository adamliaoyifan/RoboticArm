# 2026-11-18 -- Current-route documentation alignment

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PROJECT-COMPREHENSION-20261118
- subtask: README-ALIGNMENT
- base_revision: 41f80627bd23b6dbd33a80f3d81811adaf29d4bf
- started_at: 2026-11-18T09:47:21+08:00
- completed_at: 2026-11-18T09:56:31+08:00

## Summary

Aligned current-route entry documentation and height comments with current
implementation, and reviewed remaining cognition findings from first principles.
No runtime policy, public name, geometry value or configuration changed.

## Requirement

- Implement user-confirmed README/explanation/comment corrections; discuss
  concentration, file splitting and naming without speculative refactoring.
- Follow `docs/plans/PROJECT_README_ALIGNMENT_20261118.md` at
  `6b2095ec91f11b3735ee759a36b771db428c738e`.

## Changed

- Added root entry and current-route navigation; corrected effective profile
  default, retry setting, backend implementation versus qualification, snapshot
  lease scope, active-scene export path and site ROS environment scope.
- Corrected solver/oracle v4 height versus v3 archive explanation; export tool
  docstring now identifies current source/build authority.
- Recorded why state/file metrics do not mandate splitting, and when naming
  or docstrings suffice versus actual ownership/API changes.

## Verification

- `scripts/production/run.sh /usr/bin/python3 docs/status/evidence/project_readme_alignment/20261118/verify.py`: pass.
- Four existing selected profile/compatibility unit cases passed; 32 deselected.
- Default/empty-profile/CLI precedence, active height and offline geometry export
  checked; two changed Python files have identical executable AST excluding docstrings.
- New local link targets exist; preserved input hashes agree. Source share
  overrides are explicit and do not certify installed peers.
- `bash scripts/check_agent_contract.sh`: pass before closure; final lifecycle
  check recorded separately. `git diff --cached --check`: pass.
- Not run: simulation, hardware, complete-chain acceptance or onboarding timing;
  documentation-only scope. Two offline harness setup failures preserved.

## Result

- pass at `f217f740f8088497e0b654178315987af7fd14c0`.
- Remaining design findings discussed, not dispatched or implemented as refactors.

## Pointers

- `docs/agents/discuss/2026-11-18_0947_project-readme-alignment.md`
- `docs/status/reviews/PROJECT_COMPREHENSION_DISCUSSION_20261118.md`
- `docs/status/evidence/project_readme_alignment/20261118/verification.json`
- `docs/status/evidence/project_readme_alignment/20261118/README.md`
