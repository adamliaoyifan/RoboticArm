# 2026-11-08 -- OCC 消费语义产品修复方向裁定

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

按D2原生接口与f646df8a源码复核，选择保守O桥映射+共同候选合法性修复+正例覆盖准备。保留O核心cbdd5364控制，不在本轮引入O原生候选枚举替换共同solver，不放宽G unknown语义。产品差异进入新修复候选/更高代任务，旧冻结不改，不沿用“仅缺摘要”的K01补采计划。

## Decision

1. O桥已有每列active_count与known_count。候选最小映射：active_count>0、known_count==active_count且无occupied才为free；有occupied保持occupied，其余unknown；非法计数/身份/数据缺失按错误处理，零活跃格不能充free。confidence与known_ratio等字段不得把部分列知识包装为体积free。落实于C1桥新产品候选，保持固定O核心不变。应核验两个计数确属同一冻结列域/快照，不能只比较无身份的数值。
2. 双侧继续使用共同solver；对候选足迹的实际正面积格覆盖、occupied高度、hull/支持/已放箱清隙执行产品边界验证，再排序/返回合法候选。不能仅中心点通过而向调用者返回非法候选。修复采用现有冻结数值/策略，不调穿透阈值，不改两后端输出为逐项相同。G整列free是本轮保守路径，原生ROI优化可后续实现。
3. S-free采用确定性多视角深度射线，在准备阶段验证目标放置区确有覆盖；若依赖整列投影free，则验证相应活跃列全覆盖。双侧使用同一输入序列，分别以自身实际观测结果证明正例；输入验证或任一侧能力不足维持NE/BLOCKED，不能用GT填free。
4. O QueryFreespace.srv的确提供snapshot lease上的全体积候选查询，并区分support_kind。它是候选枚举接口，不是任意既有候选的bool验证服务。当前不将其替换共同solver，以免改变候选来源、策略与比较工作量。后续优化可明确适配边界后接入。G另已有QueryCargoCellsV2/GetCargoVolumeV2等体素读取接口；“无原生QueryFreespace枚举器”不等于“无体素查询能力”。

## D1 remaining issue

f646df8a保留内部货物的回归修复有价值，但wall_evidence = 没有任何完整内部格occupied不是墙来源证据。货物可以只占据跨内壁的边界格内侧，而所有完整内部格均free/unknown；该图与纯墙图在现有输入字段下不可区分。全图有无另一个货物不应改变同一边界格的真实几何解释。

默认保留occupied边界格。只有原生来源/可验证的局部语义能够区分确定的静态墙体部分时，才可采用相应描述符解释，且混有传感器/货物证据时不能清除内部部分。最小实现无需新增来源协议：产品候选避开保守边界占据。oracle同样不能用fixtureGT或环形分布推断内部无障碍。

## Verification and next step

这不是新的性能或实机门，而是冻结I4错误映射/候选合法性要求的产品修复。新代实施计划应绑定准确G/C1/O/T提交与实际差异，按修改影响确定回归：

- O桥部分已知列不得授权free；完整已知无occupied可为free；零活跃/错误计数/身份混合拒绝。
- 边界环存在货物且完整内部格无occupied，候选仍须被拒；内部货物控制保留；确定安全位置可返回。
- 同一新输入下双侧各自至少一个观测known-free合法候选，所有返回候选通过独立oracle；不要求位置/数量相同。
- 保留reset、身份、deadline与入口/提交token的受影响回归；候选摘要缺失需补采但不代替业务证明。

先产品与工具离线控制及非计分预演稳定，再冻结、产生影响驱动的补采矩阵。K01_SUPPLEMENT_PLAN.md的“唯一剩余缺口”“预计全PASS”“G正例NE不阻断”口径已被D1/D2诊断取代，需由新计划显式标记被取代，不原样执行。

## Pointers

- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md
- docs/agents/reviews/2026-11-17_2320_legacy-2026-11-08-occ-d1-d2-disposition.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/D1_D2_DIAGNOSIS.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/K01_SUPPLEMENT_PLAN.md
- cbdd5364:src/uld_occ_observer/srv/QueryFreespace.srv
- cbdd5364:src/uld_occ_observer/src/snapshot.cpp

## Clarification -- 2026-11-08 11:56

初始化不能与投影混称：G _clear_grid 重建未观测网格，O CellBlock 的known_位图清零、read返回false表示unknown；两侧未观测空间均不自动为free。G采用显式网格状态，O采用稀疏known标记与占据值，存储方式不同。更新阈值/概率模型不在此次逐参数比对范围，不能声称逐体素分类规则完全相同。

已证实的不一致在投影：G列内有任一活跃unknown就不标整列free；当前O桥至少一个known且无occupied就标free。例：74个活跃体素中1个free、73个unknown，G输出unknown，O桥输出free。原生O体积查询不因此失效，是桥给消费者的free强度不一致。共同使用方应使用证据强度一致的语义；地图和候选数值无需一致。
