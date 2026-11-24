# 2026-11-24 -- G12 T1 T2 installed regression and adversarial mechanisms, no live

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: integration
- parent: PACKING-SEARCH-20261119
- subtask: G12-OFFLINE
- depends_on: G12-E0
- revision: cc41a2e88b57df3c249675f1e37a5ed5c52d97d6
- generation: 1
- plan_revision: 4dd7c272874b9194987b1f189c852454eb91f443
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-24 11:37 -- codex/gpt-6

E0 passed at 4dd7c272874b9194987b1f189c852454eb91f443; tested product cc41a2e88b57df3c249675f1e37a5ed5c52d97d6 is in /home/adamliao/.cache/elfin-g12-e0. Read CONTRACT.md and dispatch_bundle.json for exact cwd/argv, expected IDs, variant expectations, output paths, caps and verdict rules. Bundle SHA c8f8b7fa98cb95159e121f29eb05b9588a67e32eeafb4725687559c1a7e37813; protected SHA 2ab84181c4479578787c36ad2fbe21b8d685478c5fda12173295f3ee475426d7; evaluator contract SHA 212e19fcd81afd17fa568f97292cf2a36f0ab52ce85fcbf36702ec983b9b7e24. Claim via agent_start.sh in primary coordination tree. Use the isolated install, never primary install. Execute commands.verify/install/regression/owner_controls and native_configure -> native_build -> native_tests in sequence, then native_owner and release_gate_controls. Save exact T1.json and 36-group T2.json with actual variant observations and artifact identities; enclosing-suite pass cannot substitute missing variants. Missing variant means not_evaluated and no T3. Limits: each offline command900s, build1800s, total4h, new explicit RPC512/process128, new probe evidence2GiB; regression internal calls separate. Preserve every failure and stop for engineering on implementation/capture gaps; do not rewrite probes. Baseline455 exact IDs, separate34 owner cases and native13 all must pass with zero failure/error/skip. The untracked native-cycle original stays untouched and excluded. Only permitted writes are evidence/results/control, source and install stay frozen. Record pre/post hashes. P2/P3 deployment and P1 live remain not_evaluated; no performance/capacity claims. Do not execute rehearsal/campaign/simulation commands or create reviews_live_release.json. Return reports for independent reviews T3 decision.

## Pointers

- `docs/status/evidence/g12_engineering_prerequisites/20261124/CONTRACT.md`
- `docs/status/evidence/g12_engineering_prerequisites/20261124/dispatch_bundle.json`
- `docs/status/evidence/g12_engineering_prerequisites/20261124/FREEZE.json`
- `docs/status/evidence/g12_engineering_prerequisites/20261124/mechanism_matrix.json`
- `docs/agents/reviews/2026-11-24_1048_g12-experiment-plan.md`

## Open

- Execute frozen T1/T2 only against isolated committed workspace; exact455 plus separate34 and native13; independently audit36 groups and real journal controls. No source/config/hash edits, Gazebo, rehearsal, scored boxes or self-release.

