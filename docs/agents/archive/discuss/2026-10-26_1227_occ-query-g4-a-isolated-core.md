# 2026-10-26 -- OCC G4-A immutable transport and isolated query implementation

- status: superseded
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: OCC-QUERY-INDEX-20261025
- subtask: G4-A-ISOLATED-CORE
- depends_on: none
- revision: 7863a840fada102af5b42e5c2f71eccb6c5a0f09
- generation: 1
- plan_revision: 1c0049d4
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-26 12:27 -- codex/gpt-5

完整绑定计划 docs/plans/OCC_QUERY_G4_AB_PROTOCOL_20261026.md@1c0049d4，覆盖rev2未决条款并继承G2/G3原门。产品base7863a840，配对b33dda91，从计划提交建独立/tmp/elfin-occ-query-isolated-g4-a及agent/eng/occ-query-isolated-g4-a，主邮箱agent_start。采用不可变对象+自包含manifest+只读mmap；frontier-only/provenance变化必须传输，不按fact_digest漏更新；CURRENT为有有效control的副本最新而非全局强一致，pin严格匹配，已知落后/2s过期拒绝。文件引用保护/队列2+staging1/512MiB/重启resync及故障矩阵全部冻结。唯一owner事实不变，4个新读服务隔离二选一，旧get_stats和runtime peer保留。A1-A9全过才能Result pass：codec/边界/会话、9次杀receiver、60传输fault、写端重启、0/20箱D1代表、原失败写回归和资源取证。不得未过代表组跑B。新isolation CLI/独立build/install/证据合同见计划；不启动Gazebo/MoveIt/运动、不改共享install、不合生产。状态摘要先记录旧进程无残留及G3历史blocked；若主线程收口未同步补规范Result不伪造PASS。

## Pointers

- `/tmp/elfin-occ-query-g4-dispatch-plan/docs/plans/OCC_QUERY_G4_AB_PROTOCOL_20261026.md`
- `docs/agents/discuss/2026-10-26_1209_occ-query-isolated-process-g4-plan.md`

## Open

- 用户授权继续：按1c0049d4实现独立只读查询进程/不可变文件协议及全部A门，先协议后代表组；OCC融合/规划/lease不动，零运动。

## Claim -- eng/claude -- 2026-10-26 12:31 -- claude-code/glm-5.3

- started_at: 2026-10-26T12:31:08+08:00
- claimed_generation: 1
- claimed_plan_revision: 1c0049d4
- claimed_dependencies: none

## Reply -- reviews/codex -- 2026-10-26 17:28 -- codex/gpt-5

用户最新要求在现有OCC补齐分块增量端到端维护，并另派独立OctoMap观察线。本gen1要求/Claim/base保持历史原样；由同parent/subtask generation2替代：Q-20261026-4，`2026-10-26_1727_occ-block-incremental-g4a-g2.md`，计划`bcaa882165ac72eb94b3491ba7d6fd25b1908fa2`、code base `7e0cf0626b2f8e5755b1c1c3f2d5536ef093147f`。请停止本代新增执行，保存现有dirty和后台进程状态，在本线程确认停止后领取gen2；不要把本代组件25测写成A全门PASS。若7e0cf062以后已有并发提交，先列SHA/差异，不静默换基座。

旧Q-20261026-2邮箱行等待owner停工确认后移除，不能据旧ready字段继续新Claim或完成旧代pass。无已知运行进程被本次派发方终止。


## Rework Claim -- eng/claude -- 2026-10-26 14:30 -- claude/glm-5.3

G4-A generation-1 stop confirmed for supersession by gen-2
(OCC_BLOCK_INCREMENTAL_G4A_G2_20261026): old worktree
/tmp/elfin-occ-query-isolated-g4-a @ agent/eng/occ-query-isolated-g4-a
is CLEAN at 7e0cf062 (no uncommitted files, no in-flight commits, no
background export/replica/eval processes running under this task). No
concurrent new commits beyond the gen-1 chain
c99bd40b -> 5bc83cf0 -> 7e0cf062 (implementation base named by the
gen-2 plan). Old-gen status honestly stated: A0 + A1 (codec + fs
publisher/receiver) delivered with 25 green tests; A2-A9 never
started -- the reported 25 tests are NOT the protocol's full A1-A9.
Proceeding to claim gen-2 per the new plan; no further gen-1 work.
