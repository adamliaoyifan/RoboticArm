# 2026-11-06 -- G1冻结与回归进度复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

当前C1工作树HEAD为114031c3646bc955089d5dc1841aad6f732d27c7且git status为空；这只证明当前跟踪工作树状态，不证明运行安装产物和他人stash恢复无损。回归清单尚不足以关闭A5；本次只复核清单与合同，没有重跑回归、重放或冻结校验。

## Findings

1. TEST_SELECTION实际记录O离线套件为252 passed、15 failed、**1 skipped**，用户摘要漏列skip。A5要求必需case failure/error/skip为0。先按nodeid判定是否属于必需受影响范围；不能把基线失败或skip作为自动豁免，也不能只因跑了额外不相关套件就全局否定G结果。
2. “stash后失败数量相同”不足以证明15项逐项都是相同基线缺陷；O-bridge亦需准确失败nodeid、assertion/trace、环境/install与实际导入路径的同条件对照。源码回到基线不意味着安装前缀或import也回到基线。基线归因与本轮满足验收是两个判断：已修改的bridge/共同consumer的必需回归若真实失败，A5仍不通过。测试期望过时应有产品合同依据后修测试并新冻结，不能为变绿放宽事实要求。
3. 清单目前只有测试短名/选择表达式和结果字符串，没有准确pytest文件/nodeid、实际命令、预期收集数量、junit/log/hash指针；无法据此独立复算结果与选择完整性。补全现有执行证据，不因补文档盲目重跑。O offline的-k表达式不能单独代替确定的选择清单。
4. reset_campaign被改称V1/V2覆盖，但没有原用例到新case的逐项映射。先列共享AdmissionGate使用路径及对应断言、时序、状态/身份检查是否实际命中；等价部分可复用，不等价的必需部分执行原约定命令或保持未评。不得以“都跑真链”认定等价；不要求新长稳或重开O历史验收。
5. 四个replay的PASS/PASS说明被选case verdict重复，不自动证明合同要求的“预演注入失败同case同失败类别”覆盖。提供原始故障case的业务终态/具体失败类别及重放事件；若K04是预期拒绝，需明确它是否也是原捕获注入故障场景，而非仅正常负例。可以复用已有合法故障载荷，不另扩大矩阵。
6. stash事故后应在正式运行前重新校验冻结的SOURCE_MAP与INSTALL_MANIFEST、实际import/dynamic库、被排除build/install目录依赖，单凭dirty=0不足。此前是否在污染期间构建/测试决定对应证据是否可复用。涉及共享stash，记录原stash对象ID和恢复依据；当前C1干净不能证明他人未提交内容仍在。不要再pop/drop/reset/clean共享或他人数据；只读核查对象与diff，缺证据则明确无法证明无损。

## Acceptance

继续既定R03双侧/R12-O缺口与正式V1/V2安排，但先补齐上述已有证据口径。若产品/工具/安装需改，停止沿旧冻结验收并新冻结新run。不得以最终V1/V2绿覆盖必需回归红；A5未闭合、R03/R12仍未评时不能全A0–A5 PASS或共同集成ready。当前记录为功能预演/冻结准备有进展、回归及全链验收未闭合。

## Pointers

- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/regression/TEST_SELECTION.json
- docs/agents/discuss/2026-11-05_1456_occ-grid-consumer-compat-claude-g1.md
- 114031c3646bc955089d5dc1841aad6f732d27c7
