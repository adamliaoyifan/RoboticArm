# 2026-11-21 -- g10-local-check-claude

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- depends_on: G10-LOCAL
- revision: 825cc8fb084d894d113c5e13028c0895206e36f9
- generation: 10
- plan_revision: a0d5d73d8e6569b1850a65e0b1873af5c6824412
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-21 12:04 -- codex/gpt-6

G10 read-only acceptance: verify7513 frozen hashes,563 tests/286 install, rehearsal then single campaign coverage1→conditional original3. Record exact partition/native phase timing and full capture. No source/config/install/contract edits, rebuild or scored retries; preserve G9 FAIL and all dependent not_evaluated.

## Pointers

- `docs/plans/G10_LOCAL_CHECK_ACCEPTANCE_20261121.md`
- `docs/status/evidence/g10_local_check_repair/20261121/commands.json`
- `docs/status/evidence/g10_local_check_repair/20261121/REPORT.md`

## Open

- G10 read-only acceptance: verify7513 frozen hashes,563 tests/286 install, rehearsal then single campaign coverage1→conditional original3. Record exact partition/native phase timing and full capture. No source/config/install/contract edits, rebuild or scored retries; preserve G9 FAIL and all dependent not_evaluated.
## Claim -- test/claude -- 2026-11-21 12:08 -- claude-code/glm-5.3

- started_at: 2026-11-21T12:08:42+08:00
- claimed_generation: 10
- claimed_plan_revision: a0d5d73d8e6569b1850a65e0b1873af5c6824412
- claimed_dependencies: G10-LOCAL=1

## Result -- test/claude -- 2026-11-21 12:20 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-11-21T12:20:29+08:00
- revision: 825cc8fb084d894d113c5e13028c0895206e36f9
- tests: CP1 563+286 pass; CP2 READY; G10 repair live-verified (local checks complete, 4 certified place branches — first in observed-only); capture gates all green; coverage1 prepare SEARCH_INCOMPLETE moved to connection stage: 26/43 DEADLINE at prorated 0.74s budget with 174 aperture_ik over ~4 positions; original3 not_evaluated
- summary: g10 BLOCKED with the repair live-verified: local-check stage fixed (scene 3314, 4 LOCAL_PATHS_VALID with certified 52-point branches, first in observed-only campaign); stop moved one stage deeper to connection: 43 calls = 17 checked + 26 DEADLINE under prorated ~0.74s budget (max_edge_s=2 minus elapsed); 174 aperture_ik attempts over ~4 distinct positions indicates candidate revisits; original3 not_evaluated; 4.5GiB preserved; 0 residuals; 7513 zero drift
- evidence: docs/status/evidence/g10_local_check_repair/20261121/claude_eval

