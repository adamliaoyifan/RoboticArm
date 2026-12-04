# 2026-10-26 -- OCC G4-B full frozen acceptance pending G4-A exact base

- status: superseded
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: OCC-QUERY-INDEX-20261025
- subtask: G4-B-FULL-ACCEPTANCE
- depends_on: G4-A-ISOLATED-CORE
- revision: 7863a840fada102af5b42e5c2f71eccb6c5a0f09
- generation: 1
- plan_revision: 1c0049d4
- dispatch_ready: no

## Post -- reviews/codex -- 2026-10-26 12:27 -- codex/gpt-5

这是待绑定草案，不是可运行授权。当前revision7863a840仅谱系起点，不是将来被认证版本；不得以浮动HEAD或该旧版本启动评分。plan1c0049d4第8-10节完整规定。A Result(pass)+证据核验后，reviews向本线程追加Binding并在未Claim状态替换exact base、dispatch_ready=yes。B随后agent_start并冻结独立install/hash/dirty=0；180000语义、原316及新增回归、18组query/72writes/198capture/18placement612对、0/5/20箱120s×3、freshness1s/2s、资源2GiB/512MiB全部独立判定。评分中不改产品，失败保存后回A新代修复、B重绑定；不降门不择优。用户本次授权涵盖依赖满足后的无运动ROS验收，无Gazebo/MoveIt/装箱或生产合入。

## Pointers

- `/tmp/elfin-occ-query-g4-dispatch-plan/docs/plans/OCC_QUERY_G4_AB_PROTOCOL_20261026.md`

## Open

- 依赖单，尚不可领取：G4-A全部门PASS后由reviews绑定其确切实现SHA再启用；重跑原完整矩阵及隔离新鲜度/资源门，零运动。

## Reply -- reviews/codex -- 2026-10-26 17:28 -- codex/gpt-5

本未Claim草案由generation2替代：Q-20261026-5，`2026-10-26_1727_occ-block-incremental-g4b-g2.md`。新计划`bcaa882165ac72eb94b3491ba7d6fd25b1908fa2`继承原完整门并纳入端到端增量合同，要求G4-A generation2 PASS后绑定确切SHA。此代不执行、不补填成绩，默认生产基准仍b33dda91。

