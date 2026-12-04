# 2026-11-06 -- G2双freeze-v2合并复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

原“用新A0覆盖旧run03”问题已从来源选择中去除：现REUSE_MAP共184个ID，142来自g2/run02、42来自g2/run03，均为新freeze-v2运行。但当前合并器A5豁免仍fail-open，终版独立判官的全PASS不能据此直接背书。无需因此重跑产品，先修离线汇总逻辑和报告算术。

## Findings

1. g2/run02原账本有3个必需FAIL：V2-G-cuboid/R03、V2-O-cuboid/R03、V1-O-cuboid/K03/E4。因此184必需ID中应为181 PASS、3 FAIL，不是182/184；187/188 V1及31/33 V2是含额外终态的另一分母，不可混用。g2/run03已作为这三个ID及同组其他case的来源，原失败仍保留。
2. 当前merge_verdict.py A5对任何非PASS读取整个verdict的字符串用正则找case ID。若未找到仍属于该run的权威ID，便豁免；因此未知/全局A5失败（例如回归失败或缺重放，完全无case ID）会产生named=[]、still_ours=[]并被当“仅涉及被取代ID”通过。这未证明缺陷局限于被取代项。实际run02给出的A5缺陷是K03/E4缺consumer事件，R03两个FAIL只是被扫描到的其他门文本，不能都称为A5缺陷。
3. 应以结构化A5问题列表区分run全局缺陷与case局部缺陷：全局/未知/空问题明细不得豁免；case局部只有明确旧ID被有效新来源替代且该新来源具A0/A1/A5、同case载荷与版本依赖证明时才豁免。只读取A5问题，不扫描整份verdict混入A2/A4文本。输入来源必须与提供的run verdict一一绑定，复用有效性不以数量或标签推断。

## Acceptance

针对现有A5接线族加上三种实际汇总入口控制：无ID的回归失败不能变PASS；尚属权威来源的case证据缺口不能豁免；明确被替代的K03/E4局部缺口可在新来源证据有效时通过。保留旧MERGED_VERDICT，新判官/输出记录精确版本。无需重跑ROS或184case；更正FINAL_REPORT的181/184与A5缺陷范围。其余源运行A0/A1及case正确性沿独立判官原结果保留，本次未逐字重验全部内容寻址对象，不宣称做过全载荷独立认证。

## Verification

只读查FINAL_REPORT、MERGED_VERDICT、REUSE_MAP与两次源VERDICT；从原events.jsonl提取三个case_terminal FAIL。检查merge_verdict A5分支，未执行产品或变更原归档。

## Pointers

- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/MERGED_VERDICT.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/REUSE_MAP.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/run02/VERDICT/VERDICT.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/run03/VERDICT/VERDICT.json
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/merge_verdict.py
