# 2026-10-23 -- 连续支撑面选点讨论

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

用户讨论在ComputePlacement引入放置后2.5D高度图连续性cost，鼓励箱间贴合、形成未来可叠放平面，允许间距2cm起。本轮只讨论，不修改产品/约束。

## Findings

当前compactness=1-peak/inner_h，仅奖励低放，不度量邻接紧密度。same_layer_clearance_m冻结5cm。surface分辨率5cm不能精确表达2cm缝隙；保留实测箱体有向footprint用于距离/支撑几何。候选排序support_layer/depth/route_clearance先于score；atlas分组也在score前，单加权重可能对选点无影响。

## Proposal for discussion

硬门仍负责稳健避碰、真实接触支撑、合法舱内、可执行路线。几何距离语义及2cm是否物理下界需明确，不与Attachment裕量重复叠加。对候选构造临时预测高度图，仅用于评分，不写实际occupancy或冒充已观测支撑。软评分奖励同高邻箱的平行邻接边长（距离靠近允许下限且有上限），增加基于明确未来footprint集合的可用叠放窗口面积/连片度，惩罚狭长废缝及高差，保留低层和路线约束。不要只最小化全图高度TV或最大连通块面积，避免细长条、平台高度不齐、跨空隙伪支撑和无可达路径。2cm缝保留为非支撑，禁止形态闭运算填成实体；多箱支撑须另有接触面积/跨度/稳定性验证。

旧支撑门保守包络混用问题不因新score解决：必须先有合法叠放候选才能排名。建议离线固定候选/同一快照对照，记录各cost贡献、实际排序key、候选截断及选中原因，再讨论修改与闭环。不承诺当前5箱停止会由评分解决。

## Pointers

- /tmp/elfin-master-pack-baseline-g3/src/luggage_packing/luggage_packing/placement_solver.py:462
- /tmp/elfin-master-pack-baseline-g3/src/luggage_packing/luggage_packing/placement_solver.py:857
- docs/architecture/placement.md
- docs/status/evidence/occ_owner_b1/pack_to_stop_20261023/stack_support_audit.json

## Historical provenance

Imported from `docs/agents/eng/2026-10-23_placement-continuity-discussion.md`; original SHA-256 `d7ae0ae2d21877cde313f70e518881e53cd319658c50f2afe843915828625aaa`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
