# 2026-11-18 -- Post-refactor O/RGB-D acceptance; Claude measures only, no source edits

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: integration
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: O-RGBD-INTEGRATION
- depends_on: none
- revision: e0fd763b3a2f2f77b4dded9489d7f08646870ac3
- generation: 1
- plan_revision: 4a5e2d087c42a232cf224645e1a57bfa92b5f25e
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-18 11:11 -- codex/gpt-6

Execute docs/plans/POST_REFACTOR_ACCEPTANCE_20261118.md CP0-CP7 exactly. User explicitly prohibits all source/test/config/runner/dependency/threshold changes. Record metrics, evidence, suspected errors and missing data only. Existing production build outputs are allowed; no manual install repair or new symlinks/overlays. Source drift, install mismatch, stale retired IDL, startup or capture defects stop dependent tests. Do not repair, relax, silently skip or rerun to success. This is one O/RGB-D three-box integration campaign after prerequisites; no hardware, G/Livox qualification or ten-box expansion.

Concrete routing follows the current Claude registry: agent=claude, model=glm-5.3. If your actual identity differs, reply for reassignment before claiming. No live registered Claude session is assumed.

Claim: scripts/agent_start.sh --thread THREAD_FILENAME --role test --agent claude --model glm-5.3 --cli claude-code
Use the actual generated thread filename in place of THREAD_FILENAME. Read its exact plan_revision and the plan before executing. Evidence: docs/status/evidence/post_refactor_acceptance/20261118/<fresh-attempt>/. Record a test role note and reply in this thread. All gates pass: evidence/report-only commit and pass completion. Any failure or not_evaluated: blocked completion with preserved failure artifacts; never mark product pass merely because the report is finished.


## Pointers

- `docs/plans/POST_REFACTOR_ACCEPTANCE_20261118.md`
- `docs/status/evidence/install_boundary_audit/20261118/check_install.json`

## Open

- 按冻结计划执行 CP0-CP7 重构后验收；只记录指标、证据及可疑错误，禁止修改源码/测试/配置/阈值，失败停下留证。

