# 2026-11-17 -- 删除三个旧原型名称 IDL

- role: eng
- agent: codex
- model: gpt-6.1-sol
- cli: codex
- status: open
- base_revision: cb3513fd
- generation: 3

## Summary

按用户追加授权删除 PlanNextCargoView、OperatorPrompt、LoadTaskStatus 定义及生成
声明；实现和离线验证完成，提交因环境 `.git` 只读尚未完成。无其他生产行为或
PF-A1断言修改。解释该断言只是旧函数名源码匹配，以及独立验证安装与真实运行安装
的区别；实测生产安装仍有旧生成类型，新安装已经没有。

## Verification

从空目录配置构建并独立安装，12个累计退役类型无生成/Python导出/动态符号，
117个保留IDL的189实例CDR往返通过，五套相关测试146项零失败/错误/skip。
初次系统fastcdr配置引起的头文件缺失保留完整日志，纠正Humble依赖前缀后通过，
没有修改源码或放宽验收。未启动ROS/仿真/实机，未覆盖install-production。

## Pointers

- `docs/status/reviews/LEGACY_CLEANUP_DESIGN_PURPOSE_20261116.md`
- `docs/status/evidence/legacy_string_idl_cleanup/20261117/manifest.json`
- `docs/status/evidence/legacy_string_idl_cleanup/20261117/REPLAY.md`
- `docs/agents/discuss/2026-11-16_2355_legacy-cleanup.md`
