# 2026-11-21 -- G11 候选覆盖调查派发

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

按用户授权生成 G11-COVERAGE-DIAG generation 1，只读调查交给 test/claude/glm-5.3。先资格化方法并逐条复现原352唯一分支，再扫描预先定义的原网格/半格/原中心邻域，最后定位已有枚举、内缩边界和续搜的遗漏。只允许新增本任务证据适配器及协调记录，不修改产品，不运行仿真或计分案例。

## Acceptance

原352分支 accepted/reason 全等（320 outside_hull、32 volume_unknown）；声明搜索域覆盖率、完整键集合及未评估部分可核对；新增合法中心由原消费者复核，结论仅限准入。无见证不能推出观测不足或物理放不下。4h、200万次准入、2 worker、8GiB RSS、4GiB新增证据；预算不足必须 partial/blocked。三件套与失败数据必须完整保存，全部历史判定保留。

派发输入121条CDR的压缩及解压SHA已逐项核验，135项输入冻结；原7525项保护面及本次输入清单在派发前校验。执行者须前后再次独立核验。诊断脚本先资格化再扫域，不允许复制谓词或用fixture填现场缺件。

## Risks

归档重建或生产 replay 辅助可能缺能力；遇到缺件明确 not_evaluated，不猜测默认值。有限域不证明连续完备性，准入成功不证明IK/连接/执行成功。无回波、部署结构、第二视角及 connection 实证均保持独立开放项。

## Pointers

- `docs/plans/G11_CANDIDATE_COVERAGE_DIAGNOSIS_20261121.md`
- `docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/inputs.json`
- `docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/commands.json`
- `docs/status/evidence/g11_observation_review/20261121/REPORT.md`
