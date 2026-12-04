# 2026-11-26 -- Development line integration

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

按用户授权合入 refactor/packing-call-route-consolidation-20261116；master 不变。
研究合并 30907231，硬件 dry-run 移植 7c4351f6，研究场景兼容修复 378a5027。
先实测失败，再修复；296 研究测试、128 硬件/pick 用例及 79 子测试通过。
未重建 install、未做 live；原验收证据不重新背书新 HEAD。

## Changed

- 研究前代改动收敛到 CPU benchmark 分支，一次合入；生产策略不切换研究后端。
- dry-run 保持检测-only，不运动、不依赖运动服务，检测失败 exit3，输出质量指标。
- 退役配置迁到具名研究 fixture，原几何逐字段不变；显式场景输入继续支持部署场景。
- 历史 up atlas 从原 ZIP 按原 SHA 恢复；未造数据、未改既有测试断言。
- OCC 比较/评分独立历史分支暂缓，保留原脏内容、冻结 worktree 与证据。

## Verification

见 REPORT.md/COMMANDS.md。原始研究 attempt01=18 error/1 fail，attempt02=5 fail，
attempt03=296 pass；每次均有明确修复原因与保留日志。硬件红测10 fail/1 pass，
最终128 pass/79 subtests。103 主工作区原有内容哈希一致（排除本任务 OPEN.md），
其他27工作区 HEAD/status 一致。git diff --check 通过。

## Pointers

- docs/plans/2026-11-26_development-line-integration.md
- docs/agents/discuss/2026-11-26_1343_development-line-integration.md
- docs/status/evidence/development_line_integration/20261126/REPORT.md
- docs/status/evidence/development_line_integration/20261126/MANIFEST.json
