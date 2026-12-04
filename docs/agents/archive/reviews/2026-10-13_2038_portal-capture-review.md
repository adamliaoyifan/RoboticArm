# 2026-10-13 -- Portal capture diagnostic review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

接受本次非计分诊断作为新增证据，BASELINE G1 仍为 blocked，不签 B4/B5/B6 或整体集成。
4 个保存的目标在捕获场景经 certifier 的 ACM 组合后均报 elfin_link1 / b-payload 碰撞，
与 MoveIt -27 一致。这已经定位到附着载荷目标构型，不再只是一个未知错误码；
仍不等于 MoveIt 自身接触列表、portal 生成根因或整个候选集合不可解。

本次检查 e3a1968 差异，重跑 6 项离线测试全部通过，校验请求哈希、语义往返、
828 槽位、起点一致及四份场景的显式 ACM 矩阵。没有启动服务、selector 回放或仿真。

## Findings

### P2: 缺失限位被误归为关节越界

`portal_goal_classifier.py:67-88` 把 no URDF limit found 加入 outside，随后返回
GOAL_OUTSIDE_URDF_LIMITS。对原 portal_00 仅去掉 joint2 限位即可复现。
缺失限位应是不可评估或输入缺陷，而非越界；URDF 应用 XML 解析，避免属性排列等合法
格式被正则漏读。本次原始六个限位齐全，因此不推翻四个目标的碰撞证据。

### P2: 精确关节去重不是场景等价去重

`moveit_edge_adapter.py:682-703` 的键含错误码、精确目标及起点，不含场景、附着或 ACM。
同关节但场景变化的失败会只保留首次快照；计数不能说明每次都是相同碰撞原因。
后续若依赖它比较多候选或跨请求，应纳入场景内容身份或明确按请求隔离。
本次结论限于四份实际保存的场景，不将 248 次出现全部当作独立碰撞验证。

## Evidence Limits

- 捕获是调用前 get_scene 的副本，不是 MoveGroup 在服务端原子冻结并回传的场景；
  诊断还调用了 `_composed_acm`。因此表述应为捕获场景上的 certifier 判定，不声称两检查器逐字节同输入。
- ACM 中没有 payload 显式行本身不是缺陷，touch_links 是另一条附着碰撞许可机制。
  不应将 link1 添加到 touch_links 或豁免碰撞以换通过。
- 完整 Select 请求能反序列化，不等于 selector 行为已复现。原 manifest 的
  capture_complete=false 不能自动改成通过；应在未来按实际重放范围单独验收。
- 本次再序列化字节与原文件不完全相同，但消息语义往返一致，原文件哈希一致。
  捕获字节身份和消息语义身份应分开使用。

## Decision And Scope

按历史补充诊断收录，不追认其为 G1 原范围内的通过，也不倒签新的领取或执行授权。
作者所述用户直接授权只作来源记录；此次 review 不把它改写为之前 reviews 已派发。
原 G1 要求不改写，不新增 OPEN 行，不派发 SEED-CHAIN 或计分运行。

下一项若获批，应是有限的离线 portal 根因/修复任务：先核对请求实测尺寸和附着变换到
b-payload 的链路，再追踪四个 portal 目标的来源及带载有效性筛选；必要时在冻结请求
中探索合法 portal 分支，最后才验证完整 Select。请求中的高度约 0.417 m 需追溯测量来源，
不能直接以目录尺寸替换，也不能未核对就归咎 portal 采样未考虑载荷。
后续实施范围改变时采用同一 parent/subtask 的更高 generation，并冻结可执行验收后派发。

## Pointers

- `docs/status/evidence/master_pack_recovery/2026-10-13_g1/capture/review_2038.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g1/capture/diagnosis.md`
- `docs/agents/eng/2026-10-13_2025_master-pack-baseline-g1-portal-capture.md`
- `docs/agents/discuss/2026-10-13_1639_master-pack-baseline-g1.md`
- `/tmp/elfin-master-pack-baseline-g1/src/luggage_planning/luggage_planning/portal_goal_classifier.py`
- `/tmp/elfin-master-pack-baseline-g1/src/luggage_planning/luggage_planning/moveit_edge_adapter.py`
