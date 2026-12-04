# 2026-11-07 -- G3 证据与新增断言复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

核对9bdabbb8、G3补采矩阵及MERGED_VERDICT。R04双侧替代关系确实记录为run05，旧失败保留；但尚不能背书G3全部要求兑现。仍有三个原清单内的阻断点，均已通过离线控制复现。未运行ROS、未修改产品或原归档。

## Findings

1. **F04：运行输入探针覆盖不是必需条件。** a0_verify只验证存在的input probe，没有与必需进程/实例/输入集合对账。将run04六组真实MODULE_PROBES复制到临时目录、删除全部22条input探针，保留其他探针和原始账本，再调用真实verify，结果仍PASS、problems=[]、closure_gaps=[]。1033是混合探针总数，不能证明输入覆盖。chains._probe_inputs在spawn前扫描部分命令行参数并哈希，记录name/path/hash，没有PID/starttime或实际加载关联；这些记录本身证明启动前文件状态，不能直接描述成进程加载字节的证明。修复应沿原要求补覆盖集与实例关联；先盘点真实22条是否足够，不直接重跑184。

2. **F07：顺序断言未实现身份join。** _order_problems仅按case/事件词过滤并取各类最小mono_ns；reset仍为token in reset_case（非精确相等），producer_restart不限定case；不核对request_id/backend/epoch/generation/reset操作关联。构造R03四个阶段来自不同请求、交替G/O、不同epoch，只保证时刻递增，函数返回[]。w20仅将reset_case改OTHER，证明标签缺失会拒绝，不证明错误身份关联会拒绝。应验证同一事务/请求链上合法的旧新epoch转换、对应reset回执和producer实例，而非简单要求所有epoch相等；同时拒绝重复/歧义阶段。

3. **F07：独立oracle信任候选自报格子，几何检查可被绕过。** oracle.verify_candidate优先使用candidate.ix0/iy0/cells_x/cells_y而非从实际center/yaw/尺寸重算，并裁剪越界格；未校验二者一致。实测4×4图中只有(0,0)空闲、候选中心实际覆盖四个occupied格；候选自报只覆盖(0,0)，五腿全PASS；去掉自报索引、按几何计算则FAIL_4_cells。重新调用相同oracle不等于该oracle已实现约定。另静态确认hull判断只用inner_size矩形、不使用chamfer几何；K01载荷也硬编码矩形hull。_k01_independent_oracle只取最后引用，未核对payload.map_identity与真实请求/已接纳地图，也未逐消费请求绑定完整候选集，payload policy未独立验证。应一并完成原F07的全朝向/实际hull/地图身份/全候选断言，不能仅再堵负格和极大坐标。

## Acceptance

仅处理原F04/F07未完成要求：

- A0删除任一必需角色/实例的输入探针必须具名不通过；输入集合和实际启动/加载关联可重算，旧证据不足则NE。
- 关联检查必须拒绝跨请求/跨后端/错reset/错实例拼接，即使词汇和时间顺序正确；健康旧新epoch转换通过。
- oracle从几何和真实hull重算覆盖，核对候选自报索引；非法candidate不能靠改索引、缩小覆盖、裁剪越界、忽略chamfer通过。载荷与实际请求、地图、冻结策略及全候选集合绑定。
- 控制走正式判官入口，再离线重判已有run04/run05到新目录。原载荷能支撑的全部复用；若缺实例/几何/关联载荷，列出具体受影响单元和字段后才决定补采，不直接重采184。

## Verification

review_g3_9bdabbb8/controls.json保存顺序混拼与oracle错误覆盖的输入及实测输出；a0_no_input_probes_verified.json保存从真实六组移除22条input探针后的PASS。最初a0_no_input_probes.json试图从聚合A0报告读取不存在的probes_sources，只得到零探针REJECTED；该文件是探索记录，不能作覆盖反例，以上verified文件才是有效控制。本次控制直接调用真实核验函数，尚非整套CLI变异验收。

## Pointers

- docs/agents/reviews/2026-11-06_2350_occ-g2-complete-judge-audit.md
- docs/agents/reviews/2026-11-07_1210_occ-g2-precollection-boundary.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/review_g3_9bdabbb8/controls.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/review_g3_9bdabbb8/a0_no_input_probes_verified.json
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/a0_verify.py
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/judge.py
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/oracle.py
