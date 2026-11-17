# 2026-11-08 -- D1/D2 诊断复核与处置

- role: reviews
- agent: codex
- cli: codex
- status: done

## Summary

D2 已确认 G/O 桥投影 free 判据不同，需要修复共同使用方的证据语义；不要求地图相同。D1 的墙格解释是待验证假设，a0a000df 实现存在可复现的占据漏检，不能据8组载荷通过宣布闭合。未运行产品或正式补采。

## D1

精确读取 a0a000df15fc24eb1aad2d88948ea98cf37a487a 的 oracle.py 执行控制：75×99、2cm格、所有列 occupied 且高度1.48；箱体中心(0,0,0.63)、尺寸(0.3,0.2,0.2)、地板0.53。verify_candidate 返回 pass=true、occupied_overlap=PASS。_occupied_rectangles 对内部格返回空列表，因为函数无条件将每个 occupied 格减掉容器内矩形。它不仅处理墙柱，也删除内部货物；边界格中货物占据同样无法保留。

容器descriptor给出可用边界，不能证明某个传感器occupied格内侧无障碍。需要原生地图的占据来源/独立边界事实，才能区分确定的静态墙体与传感器/货物占据；证据不足保守保留或NE，不能无条件减去全部内部。独立小参考如果也预设occupied=格减内部，只能交叉验证该假设的计算，不能证明假设成立。已知墙几何可作诊断参考，不能用夹具GT清除在线占据来认证消费者安全。

删除互斥候选之间的清隙检查方向正确；候选与已放箱之间的冻结清隙要求仍需适当证据，产品自述有检查不等于独立验证完成。

## D2

cargo_column_math.py 的 G 判据与 occ_surface_bridge.py:137–143 的 O 桥判据确有不同。known_count>=1且无occupied不推出整个候选体积已观测；同样，候选体积known-free不一定要求整列直至顶棚全已知。须按实际查询体积/原生known-free证据判断，不能把surface标签提升为更强授权。

处置不是三选一：

1. 保留unknown不等于free、候选内部需有相应观测证据的共同契约，不放宽G为“部分已知即体积free”。
2. 正例输入可采用确定性多视角真实射线，先在准备阶段验证目标箱体所需空间的覆盖；若使用G整列free这条路径，则另验证对应活跃列充分覆盖。冻结后双侧使用同一序列。0.946是当前载荷观测值，不足证明任意单视角的数学上限。
3. O桥需证明下游是否另有体积known-free查询/保护。若无，该桥标记不能独立授权；通过保守映射、明确较弱字段或原生体积查询消除过度声明。固定O核心可继续作为控制，桥/消费者如需改动则建立新候选和受影响回归，不静默修改固定版本。
4. 若覆盖或能力未实现，维持正例NE/BLOCKED；这是中间状态，不算验收闭合。不能仅修G夹具后保留O的较弱授权语义。

## Next step

先修并验证D1：内部真实障碍必拒、边界格混有货物必拒、有独立依据的纯墙格按合同解释、真实健康候选可过。再完成D2生产路径盘点与正例准备。K01缺candidate摘要仍须补证，但在语义/判官稳定前不启动定向计分；保持旧归档。新版本是否增加回归/补采范围按实际产品差异决定，不直接承诺原4组即足够。

## Pointers

- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/D1_D2_DIAGNOSIS.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/d1_a0a000df_review/CONTROL.json
- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md:67,69,75
- docs/agents/reviews/2026-11-08_occ-k01-disposition.md
