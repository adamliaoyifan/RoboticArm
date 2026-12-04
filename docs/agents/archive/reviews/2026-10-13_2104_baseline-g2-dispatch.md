# 2026-10-13 -- BASELINE G2 dispatch to Cursor

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

用户明确要求建立更高 generation 并派发给 Cursor。已创建 BASELINE G2，owner 为
eng/cursor/grok-4.7，基线 e3a1968cd6f15a99c8f98ea16f0a02e78db0e585，
计划提交 72e775e611b40ebb754bae872cbf59c5846f6347，dispatch_ready=yes。
该 Git 提交仅含 G2 计划；没有提交主树其他代理已暂存的产品改动。

新 OPEN 行为 Q-20261013-2。使用生命周期 helper 将 G1 标为 superseded 并指向 G2，
保留已领取 G1 的队列行等待 Cursor stop-ack；未代签停止确认。
已有 RUNTIME 中没有新鲜的 cursor/grok-4.7 可直接调度会话，因此这是文件派发，
不声称 Cursor 已领取或已经开始执行。

## Acceptance

G2-0 至 G2-5 冻结了完整请求、四个 portal 负例、正负行为矩阵和场景/附着身份。
维持 graph、原 828 槽及排序、60 s 路线预算、2 s 认证、原安全门。
要求同一 clean commit 的两次冷重置 Select 都给出完整认证路线，另有负例和基线回归。
这是固定夹具离线集成验收，不是总体可靠率或 G1 两箱计分通过。

允许隔离 MoveIt plan-only，累计占用上限 60 分钟；不授权 Gazebo、硬件运动、n=3、
SEED-CHAIN、学习模型、TF/Atlas/箱型/通道族改动或碰撞豁免。
细节、样本数、聚合、证据矩阵、清环境/安装/dirty 规则和停止条件见固定计划。

## Verification

计划格式与验收字段检查通过，Git 提交只包含指定计划。
派发线程与 OPEN 的 owner、generation、基线和 plan_revision 一致；旧代为 superseded。
没有运行产品测试或启动仿真；本次仅做计划与派发。

## Pointers

- `docs/plans/master_pack_baseline_g2_portal_payload.md`
- `docs/agents/discuss/2026-10-13_2104_master-pack-baseline-g2-portal-payload.md`
- `docs/agents/discuss/2026-10-13_1639_master-pack-baseline-g1.md`
- `docs/agents/discuss/OPEN.md`
- `docs/agents/reviews/2026-10-13_2038_portal-capture-review.md`
