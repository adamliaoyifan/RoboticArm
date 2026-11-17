# 2026-10-23 -- Placement布局cost模块设计讨论

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

用户问是否只在placement planner加cost，以及地图输入和模块设计。本轮只读核查和建议，无实现授权扩展或仿真。

## Verified current interfaces

placement_planner_node已有surface_v2/legacy surface_2d订阅，SurfaceContractV2含高度、valid/state/confidence、resolution、frame、revision、epoch/digest等。ComputePlacementV2携带expected_map_revision，mapper committed ledger作为已有箱体几何来源。服务只有box_wdh，typed adapter在附着后写入保守尺寸，无法同时表达名义接触几何与碰撞包络。generate_candidates在solve之前已按旧key截断top_n；selected和returned候选也各自排序。

## Proposed design (not implemented)

新增ROS-free placement_layout_cost.py / PlacementLayoutCost.evaluate(snapshot,payload,candidates,policy)->逐候选不可变CostBreakdown。节点负责冻结/校验surface与ledger同revision身份，参数和诊断；solver负责合法候选、调用评分并统一rank/截断。cost不得订阅ROS、发运动或写mapper。snapshot含2.5D已知状态及来源、精确已提交箱体轮廓/顶面、容器几何身份；payload显式分名义/测量几何、Attachment保守几何、名义候选变换及不确定界限，接口需显式补充不能猜尺寸或反除1.1。

每候选只生成局部预测patch，分别计算同高贴边、未来可用箱底窗口增益、碎片惩罚，带归一化/权重/有效性/耗时/版本。2cm间隙用连续轮廓几何，高程图5cm不能表达精确边界。预测patch保持空隙/unknown，不变成真实观测；未来窗口评价依赖有界接触支撑规则，缺失时not_evaluated不能假定通过。一次请求共享只读snapshot和基线，缓存按digest/policy/参考footprint绑定，成本评估在新排序截断前进行。硬门不由cost豁免，原先叠放候选被拒的问题仍需单独修复。

## Pointers

- /tmp/elfin-master-pack-baseline-g3/src/luggage_packing/scripts/placement_planner_node.py:464
- /tmp/elfin-master-pack-baseline-g3/src/luggage_packing/luggage_packing/placement_solver.py:945
- /tmp/elfin-master-pack-baseline-g3/src/luggage_msgs/msg/SurfaceContractV2.msg
- /tmp/elfin-master-pack-baseline-g3/src/luggage_msgs/srv/ComputePlacementV2.srv

## Historical provenance

Imported from `docs/agents/eng/2026-10-23_placement-layout-cost-design.md`; original SHA-256 `0afbf6eec6608f37ea0e0d80d716c078eebab4d62fddae0d73cf323b71874740`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
