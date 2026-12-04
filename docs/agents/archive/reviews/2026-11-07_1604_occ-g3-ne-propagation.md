# 2026-11-07 -- G3 必需未评项向门级传播复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

当前全PASS不成立。盘上run04/VERDICT_v2的ledger.state=PASS，但not_evaluated_detail列六项R03/R05/R12双后端epoch关联缺证。SUPPLEMENT_MATRIX还明确K01外部地图绑定未完成。必需项NE不能仅作附注；不判产品FAIL不等于允许验收PASS。本轮只核对状态传播及补采前规则，未重跑产品、未全面复核几何oracle改动。

## Findings

1. judge_archive先将order_identity_epoch_not_recorded从group_problems移出，后续ledger状态只看hard_problems与deadline_problems，未将order_ne_notes计入NE条件。因此这六项从门级消失。A2/A4及涉及K01外部绑定的A3/A4须体现对应必需项NE；A5 ledger至少NE，整体NOT-ALL-PASS。历史失败和已通过子检查分别保留。
2. 顺序身份关联尚未完成请求关联：_chain_identity仅返回backend/epoch；同后端、同epoch的不同请求仍无法区分。现epoch转换规则只允许reset邻接处变化；R12的合法重启/实例确认后epoch变化应按生命周期合同验证，不能用reset唯一通道误拒O的2→1重启。应先补request/operation/producer instance及回执关联，再补采；G UUID不能作数值大小排序。此为1355原请求关联要求，不新增范围。
3. K01 payload自洽不是外部绑定：补采须关联真实placement请求、已接纳map identity和对应全候选数组；不得仅复制相同epoch进两个字段作为证明。当前外部绑定开放状态须传入判门。

## Acceptance

- 修改源判官及合并器：必需NE向对应门传播；增加“ledger state PASS但必需NE列表非空”与“缺外部地图绑定”的正式入口控制，不能ALL PASS。
- 补采前短链证明同epoch跨请求拼接拒绝、合法reset/重启旧新身份转换通过（含O重启），以及候选对错地图/请求绑定拒绝；不是只证明字段存在。
- 最小补采范围按现有矩阵展开：R03/R05/R12×G/O共6个时序单元，K01×G/O×cuboid/chamfer共4个场景单元，覆盖原约定消费路径与外部绑定。可在依赖闭包允许时定向，不预设必须重跑184；旧184中的其他有效证据保留。
- 源判定、替代关系和合并判定均在新目录重算；直到必需NE清零才允许A0–A5全PASS。

## Pointers

- docs/agents/reviews/2026-11-07_1355_occ-g3-evidence-review.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/run04/VERDICT_v2/VERDICT.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/SUPPLEMENT_MATRIX.md
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/judge.py
