# 2026-10-13 -- BASELINE G1 evidence closeout

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

核对主工作区归档中的 candidate_failures.json、capture_gap.md、commit_mapping.json，
接受 G1 继续 blocked、历史案例 not_replayable、graph 仅由源码/runner 推定的边界。
没有启动仿真、改产品代码或派发 SEED-CHAIN。此次未重新计算全部 145 文件归档哈希。

失败已经收窄为 PORTAL_TRANSIT 目标无效的日志分组：43 个候选开始建路，4 组目标，
组内计数 112/112/60/60（共 344 条边失败记录，不是 344 个候选或独立实验）。
这些记录不能证明碰撞/限位根因，也不能证明其他目标位姿没有可执行路线。

## Precision Corrections

- moveit_edge_adapter 的边失败日志将关节值 round(..., 3)，因此 4 组只是在该精度下
  的目标签名；没有精确关节与提交场景，不称为严格等价的 4 次问题，更不据此实现失败缓存。
- commit_mapping 的 8 文件对应仅支持这些已核文件一致；其中部分条目记录的是摘要前缀。
  网格/纹理/SDF/URDF/Atlas 数据都会影响相应运行行为，不能说未核网格不影响运行。
  提交 blob 的哈希清单也不等于运行当时加载字节的核对。保持 full_runtime_identity=partial。
- 后续若获授权，只需一个有界的 portal 提交边界诊断工作项：原配置下捕获准确 q、
  目标约束、实际加载模型、场景/附着/ACM、有效性返回与碰撞对/限位结果，再决定修复层。
  开启现有 portal hook 不自动等于完整 Select 请求捕获；两者须分别核验。
  本记录不授权该运行，不要求重做容量扫描，不切换 lattice，不增加预算。

## Pointers

- `docs/agents/discuss/2026-10-13_1639_master-pack-baseline-g1.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g1/rehearsal/candidate_failures.json`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g1/capture_gap.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g1/commit_mapping.json`
- `/tmp/elfin-master-pack-baseline-g1/src/luggage_planning/luggage_planning/moveit_edge_adapter.py` (failure log rounding)
