# 2026-11-06 -- formal_run02/run03判门合同复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

当前2b0bfb7b的正式judge仍不满足c7039905 A0–A5。run03可按冻结执行保存原始证据，本次不干预进程或修改产品/T；不得直接采用该judge绿色作为合同验收。修复归档判官须新工具版本、新输出目录并记录其与采集版本关系，不覆盖run02或运行中的run03。

## Findings

- judge.py:411–413把A2改成所有V2、A3改成G域，使用min_pass=20/91/90，gate函数完全不阻断named NOT_EVALUATED。这不是原合同：A2为G的12个V2全部命中，A3为两后端全部必需consumer V1，A4为O的V1及12个V2。R03/G未评则A2未评；R03/O或R12/O未评则A4不能PASS。有真实失败先FAIL，其余缺失/未评须显式保留，不能以达到低数量门槛抵消。按冻结EXPECTED逐ID校验，188含附加终态不代替160个必需case集合。
- judge.py:428–435的A0只读freeze.problems及dirty，不在该路径复算实际载荷hash、导入/安装、版本与输入绑定；因此“实算自manifest”的表述过宽。空JSON缺字段也会走空problems/dirty默认值路径。缺字段必须拒绝，提供明确实际完整性核验路径与证据才能A0 PASS。
- judge.py:419–423的A1只要求mutations非空且所有值REJECTED，没有强制12个预定变异ID、完整健康控制及与当前judge/tool的hash绑定；不能凭一份任意selftest摘要宣称本树12/12有效。
- judge.py:414的A5仅以problems为空判PASS，不验证必需回归、捕获完整性与故障重放。无ledgers时循环不运行也能A5 PASS；把符号链接改真拷贝只修当前输入，不修空目录假通过。原日志被截断的run02相应失败证据应标INCOMPLETE_EVIDENCE，不能全A5 PASS。错误原文件保留、新判定单列。
- run02 R05-O同冻结诊断重放成功，只说明这次未复现，不证明原失败为环境瞬态或非产品缺陷。原case保持失败，因日志缺失其原因未定位；run03通过可形成新run的有限结论，不能回填或抹去run02。运行次数、变化范围、诊断证据与未解原因全部保留。

## Acceptance

本次不新增场景或阈值。把原判官缺件/汇总篡改/遗漏ID变异族接入正式judge完整入口：空归档、空freeze、缺变异ID、named必需case、缺失败载荷均不得假通过。A0–A5按原合同名称/作用域/证据检查，允许另附G域/O域/账本子结果但不得改名替换gate。新judge先验证健康控制及已知坏归档，再对run02和run03各自产生独立新判定。当前R03双侧/R12-O不闭合仍不能共同集成ready；工程可按blocked收口，不以agent_complete代替通过验收。

## Verification

只读核对c7039905合同§5、当前judge.py formal判门路径和formal_run02/VERDICT/VERDICT.json。未检查所有case载荷、未重跑正式judge、未干预run03。产品失败根因不由本次静态检查推定。

## Pointers

- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/judge.py
- docs/status/evidence/occ_grid_consumer_compat_20261105/formal_run02/VERDICT/VERDICT.json
- docs/agents/discuss/2026-11-05_1456_occ-grid-consumer-compat-claude-g1.md
