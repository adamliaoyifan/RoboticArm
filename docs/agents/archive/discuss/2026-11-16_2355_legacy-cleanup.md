# 2026-11-16 -- 按用户补充授权清理旧 IDL 和 ROS1 参考实现

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6.1-sol
- kind: subtask
- parent: call-route-consolidation-20261116
- subtask: LEGACY-CLEANUP
- depends_on: none
- revision: cb3513fd
- generation: 3
- plan_revision: faef8b36d58a075b7a96407fa648f291d852b66f
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-16 23:55 -- codex/gpt-6.1-sol

用户本轮补充批准计划 S3/S4 的清理范围。验收：保留原始路径、SHA256 的 ROS1 归档；静态 AST/IDL 引用扫描无剩余活动消费者；从空构建目录构建 luggage_msgs，十二个退役类型无 Python/C++ 生成物，当前 V2 类型可加载；迁移相关五套测试每 case 一次全部通过零 skip；旧原型专属测试删除；无调用函数/状态保留源码并记录历史设计依据。仅离线确定性接口覆盖，不宣称运行可靠率。所有失败日志/环境/命令留 docs/status/evidence/legacy_cleanup/20261116/。禁止启动 ROS/仿真/硬件，不修改膨胀、策略、感知行为，不覆盖 foreign dirty。当前 .git 为只读，若提交不可用必须记录工作区结果及阻塞事实。

## Pointers

- `docs/status/reviews/LEGACY_TOOLS_IDL_RESIDUE_20261116.md`
- `docs/plans/CALL_ROUTE_CONSOLIDATION_20261116.md`

## Open

- 删除六个无消费者 IDL 和旧编排原型/测试；核实三个字符串 IDL 后清理；归档 ROS1 及专属 IDL；未迁移工具不动；无调用函数仅调查。

## Post -- reviews/codex -- 2026-11-16 23:55 -- codex/gpt-6.1-sol

上一代尚未领取。严格按用户授权：PlanNextCargoView、OperatorPrompt、LoadTaskStatus 只给函数级调查结果，保留定义与生成声明，不自行扩展删除范围。旧编排两个模块与专属测试删除。干净构建预期删除九个类型（六个无消费者加三个 ROS1 专属），其余验收与第一代一致。本代完整取代第一代删除范围，原始记录保留。

## Open

- 更正删除边界：三个仅名称引用的 IDL 只调查并保留；干净构建验收九个已授权退役类型。

## Claim -- eng/codex -- 2026-11-16 23:55 -- codex/gpt-6.1-sol

- started_at: 2026-11-16T23:55:38+08:00
- claimed_generation: 2
- claimed_plan_revision: faef8b36d58a075b7a96407fa648f291d852b66f
- claimed_dependencies: none

## Result -- eng/codex -- 2026-11-17 00:08 -- codex/gpt-6.1-sol

- outcome: blocked
- completed_at: 2026-11-17T00:08:25+08:00
- summary: generation2源码清理和调查完成：9个IDL退役、旧原型/测试删除、17份ROS1文件哈希归档；fresh生成类型194实例与146项测试通过。PF-A1既有断言另记录。环境.git只读，只有提交步骤阻塞，未将基线冒充变更提交。
- evidence: docs/status/evidence/legacy_cleanup/20261116/manifest.json
- evidence: docs/status/reviews/LEGACY_CLEANUP_DESIGN_PURPOSE_20261116.md
- evidence: docs/agents/eng/2026-11-17_0007_legacy-cleanup-design-purpose.md

## Post -- reviews/codex -- 2026-11-17 09:51 -- codex/gpt-6.1-sol

在generation2基础上增量删除上述三个IDL及CMake声明；保留其他已冻结范围。核对无活动消费者/IDL依赖。空目录CMake构建消息包，验证本轮三个及上轮九个类型无生成导出/头文件/动态符号，所有保留类型CDR往返，五套迁移相关测试146项零失败/错误/skip每case一次。确定性契约验收，不宣称运行可靠率。记录独立新证据目录docs/status/evidence/legacy_string_idl_cleanup/20261117/，任何失败不覆盖。解释PF-A1具体断言和源码匹配局限、生产install与临时prefix区别；不修改PF-A1断言或生产行为，不覆盖install-production。共享foreign dirty保留；.git仍只读则记录仅提交步骤阻塞。

## Pointers

- `docs/status/reviews/LEGACY_CLEANUP_DESIGN_PURPOSE_20261116.md`

## Open

- 用户已批准删除三个仅名称引用IDL：PlanNextCargoView、OperatorPrompt、LoadTaskStatus；解释PF-A1和生产安装状态。


## Claim -- eng/codex -- 2026-11-17 09:52 -- codex/gpt-6.1-sol

- started_at: 2026-11-17T09:52:55+08:00
- claimed_generation: 3
- claimed_plan_revision: faef8b36d58a075b7a96407fa648f291d852b66f
- claimed_dependencies: none

agent_start 返回 already started，沿用旧 owner；本追加事件明确绑定本轮第三代授权，未重写上一代记录。
## Result -- eng/codex -- 2026-11-17 09:58 -- codex/gpt-6.1-sol

- outcome: blocked
- completed_at: 2026-11-17T09:58:22+08:00
- summary: generation3实现和验证完成：新增3个名称IDL删除，累计12个类型无生成/动态符号，117个保留IDL的189实例CDR及146项回归通过；已解释PF-A1源码匹配断言及实测生产安装旧生成物残留。未覆盖生产安装。只有提交步骤因.git只读未完成。
- evidence: docs/status/evidence/legacy_string_idl_cleanup/20261117/manifest.json
- evidence: docs/agents/eng/2026-11-17_0955_string-only-idl-retirement.md

