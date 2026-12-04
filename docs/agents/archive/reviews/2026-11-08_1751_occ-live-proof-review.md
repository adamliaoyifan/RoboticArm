# 2026-11-08 -- O真实预演与产品授权复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

核对bc911f93/df00af19/fdb9b321，支撑间隙单侧化方向正确，G逐候选准备验证与O真实链均有进展。保持非计分预演状态；本轮不运行ROS，不重做184。未满足的仍是1331评审已列的完整体积和真实消费边界义务。

## Findings

1. fdb9b321的O验证跳过Z边界层。sfree_o_rehearsal.py:313后固定ROI z=[11,19)，候选iz_lo=ceil(bottom/res)+1、iz_hi=floor(top/res)-1并裁ROI。对floor-relative箱体[0.20,0.40)、2cm格，完整正体积层为10..19，脚本只查11..18。缺10/19可隐藏unknown/occupied；范围空时bad仍空也会计voxel_ok。不得收缩箱体规避接触边界：层面接触不重叠，但底层10和顶层19均有2cm实厚度。用完整候选范围，ROI覆盖不足/空集合/响应缺项必须不通过，保存实际已验证体素数量。±1格原生枚举邻近仅作辅助，不证明相同候选位置/yaw/体积，不能补上漏层。
2. 产品授权未接体积证据。df00af19只改sfree_coverage_proof，fdb9b321只新增预演脚本。placement_planner_node仍用_constraint_verdict作为候选验证，其路径没有新增同快照体积读取/拒绝上方unknown。准备脚本证明此夹具健康，并不证明产品面对未知空间会拒绝。上次要求的“相同支撑面、上方unknown拒绝/已观测允许”须在真实ComputePlacement/提交边界落实；不得以offline标签或T端证明替代。最小可行路径是复用原生快照ROI查询形成窄验证器，不要求接入新候选枚举器。
3. 数值规则仍不同。solver新edge函数eps=1e-6，同时用于XY覆盖和Z穿透；oracle判Z使用1e-9。1e-7穿透在solver被容忍的镜像测试与冻结1e-9边界相冲突。按冻结规则统一新增判定的容差；已知离散yaw编码误差在解码处处理，不能全局忽略真实体积。此项是1331已指出的数值边界，并非新增阈值。

## Acceptance

只补以上原义务：完整XYZ体素覆盖并具名拒绝缺证；生产消费/提交有同快照观测验证及unknown负例；solver/oracle新增边界采用一致冻结规则。先离线控制与真实非计分短链，验证健康/缺边界层/支撑上方未知三个状态可区分，再冻结。O原生±1格对齐明确标辅助观察，不能称全候选精确等价。已通过桥保守映射与1cm穿透/面接触控制不无故重开。

## Pointers

- docs/agents/reviews/2026-11-08_1331_occ-product-repair-readiness.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/product_repair_fdb9_review/Z_COVERAGE_CONTROL.json
- fdb9b321:scripts/occ_compat/sfree_o_rehearsal.py
- df00af19:scripts/occ_compat/sfree_coverage_proof.py
- bc911f93:src/luggage_packing/luggage_packing/placement_solver.py
