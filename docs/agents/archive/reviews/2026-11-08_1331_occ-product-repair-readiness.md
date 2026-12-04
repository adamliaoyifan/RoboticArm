# 2026-11-08 -- 产品修复候选就绪复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

核对9e3fe5d1桥、fb6f1e2a求解器和9c531364夹具证明源码，接受修复方向与继续parked状态；不批准现在冻结正式补采。D1回退整格占据与O桥保守free是实质进展。尚有以下两个原合同义务未闭合，不增添性能或运动测试。

## Findings

1. **接触与穿透仍混用。** _footprint_edge_state 用height>box_bottom+support_tol判冲突。精确提取fb6f1e2a函数运行：箱底0.20、占据顶0.21、support_tol0.05，返回overlaps_occupied=false。该函数控制不是完整solver端到端运行，但直接证明新增几何检查仍漏1cm正体积交叠；边缘格不在原peak窗口时尤其相关。oracle同样沿用contact band，因此两者一致不能作独立正确性证明。按原要求区分：top高于bottom超过1e-9的真实正体积相交需拒；support_tol用于支撑高度差/间隙，不用于容许占据穿透。新函数eps=1e-6与oracle覆盖sliver门槛也应统一回冻结数值语义；若yaw为编码过的离散方向，按明确编码还原方向，不能靠扩大忽略交叠阈值解决。
2. **覆盖证明未绑定全部真实候选体积。** sfree_coverage_proof.py 的B只检查SUPPORT_BOX中心处固定0.3×0.2×0.2体积；C对全体sensor候选只做2D surface oracle。occupied支撑列不携带其上方是否unknown的信息，故B与C同时通过不推出每个C候选箱体已观测。允许支撑顶作为正例，不要求地板整列free；但真实候选的箱体空间必须由相同快照的原生体素证据验证。正式授权路径需拒绝上方缺证，不能只靠T端GT或准备证明补足产品声明。可复用G已有体素查询和O既有快照能力设计窄验证边界，具体方案先核原生查询语义，不默认新增枚举器。至少独立检查每个返回候选的体积并绑定身份；若产品依赖更弱surface证据，还需修其授权路径。

## Acceptance

按原I4处理两个针对性行为控制：边缘格高出候选箱底1cm应拒、无穿透的面接触可过；同一支撑surface但箱体上方unknown应不获观测known-free授权、实际已观测空闲可过。两项控制均需验证真实消费边界，不仅helper或GT。

O桥5/5及live扫层是桥语义的证据，不替代新S-free在O上的覆盖。当前只能称G准备验证有进展，O新夹具正例待非计分预演，不能称“双侧已证”。同一新候选、输入和实际返回集合验证后，再冻结产品/工具/输入，更新影响范围并执行受影响回归。旧K01仅摘要补采计划不恢复。

## Pointers

- docs/status/evidence/occ_grid_consumer_compat_20261105/product_repair_fb6f_review/CONTROL.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/D1_D2_DIAGNOSIS.md
- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md:67,69,75
- docs/agents/reviews/2026-11-08_1151_occ-product-repair-direction.md
