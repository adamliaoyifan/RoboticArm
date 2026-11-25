# 2026-11-25 -- Capacity acceptance: user-assigned engineer/reviewer release

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: integration
- parent: CAPACITY-CLOSURE-20261125
- subtask: CAPACITY-ACCEPTANCE
- depends_on: none
- revision: 55b1f13f677c8ebfe023a5fcbd09f87a0a752070
- generation: 2
- plan_revision: 0f71f80cc8a914097443b9296f220fb93d86ea79
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-25 21:42 -- codex/gpt-6

用户明确指定Codex同时为eng和reviewer，独立实施方分离要求撤销，Claude仍不能自签。旧任务generation1停止等待并由本generation2接续；产品仍55b1f13f677c8ebfe023a5fcbd09f87a0a752070，本次只修订review职责/门禁并补中间臂节原生控制。新dispatch_revision3 bundle SHA dd288a530639c1d5e2e705a2c0bfe6ccb8de4ea347fccc0a03db8345ae210cf4，7128保护；release SHA 71948ad18042a70ee357e97354cf777f59d4c5b130595b2fa3c76930f20a750e 已签，明确independent_of_implementation=false。先读dispatch_review_g3/CONTRACT.md和ROLE_DECISION.md；复核新增2原生/17官方CLI控制以及reviewer offline_review.json（395完整ID、143安装模块、300安装、7069旧冻结、2274预演身份均核对）。旧offline_audit.json非法JSON保留，新审计归属reviews不冒充Claude重跑。产品/场景/profile/collector字节未变，已完成E1原件绑定复用，禁止重跑旧rehearsal数组。运行新commands.verify和live_check，exit0后立即commands.main（单箱→original3），通过后核验资源再commands.capacity（三seed各最多30）；沿承合同全部指标、捕获、逐60s资源监控及失败停止。输出claude_eval_g3；总94箱/零计分重试沿承，不因换合同重新给预算。不得修改受测文件/放行/门禁，不自行重冻结。每阶段回帖并通知原工程会话。产品/capacity尚未评估；已有的release不是通过结果。

## Pointers

- `docs/status/evidence/capacity_closure/20261125/dispatch_review_g3/dispatch_bundle.json`
- `docs/agents/reviews/2026-11-25_2140_capacity-review-role-release.md`

## Open

- 新版review职责已放行：核对dispatch_review_g3后继续单箱→original3→资源门→三seed；产品不变，复用既有E1，不重复计分。
