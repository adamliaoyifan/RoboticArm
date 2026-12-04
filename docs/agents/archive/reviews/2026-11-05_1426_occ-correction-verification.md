# 2026-11-05 -- run793 撤回说明复核与资源计费纠正

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

三项核心问题及降级方向成立；撤回说明尚须修正资源保护事实范围、B3数字定义及剩余gate状态。此次只复核原合同R01–R14，没有新增验收项或产品评分。明确纠正此前reviews对“真实2GiB资源终态”的过宽背书。

## Findings

1. **R12由影响待核升级为已确认重复计费。** runner.py同时将child.pid设为backend根、os.getpid()设为tool根；resources.descendants包含根和所有后代，两个组独立遍历后直接累加RSS/PSS。6个FULL_RAY/100k触发组的resources原账本均显示backend PID同时属于tool。保护依据包含重复backend RSS及工具RSS，不是合同要求的backend+C'独占计费。runner记录均有returncode=-9和连续超限计数，只能保留“工具按错误口径触发终止”事实，不能保留“G实际超过2GiB”的产品资源结论。历史RESOURCE_LIMIT标签不删改，但新结论注明错误计费触发，合同资源门NOT_EVALUATED；不能从现有只存总RSS的tick恢复每PID真实RSS，也不能将错误总数简单除2（工具自身还在其中）。CPU分组亦重叠，跨组求总值会双计；各项逐一按原计费合同复算。

2. **B3数字要绑定起止点和流。** 独立重算deploy_chamfer_b00/G：t0=4440666919980704；最后发送距t0为1445.130794785s；最后终态距t0为1447.442210379s。未复现“整个窗口持续1444.8s”这一t0口径；若使用其他起点须给字段定义。481/540在t0+150s后发送、窗内21/240查询完成均成立。input迟到P95=1256.467534275s，query迟到P95=1253.359073456s，不能统称单一P95=1256s。O同组300输入OK、239查询OK及1条ERROR/NO_DATA成立；缺window_start不妨碍由每条planned/actual重算迟到：input P95=18.502584ms，query P95=271.645974ms，query明确不达20ms发送资格。其他组的原始计数及两流迟到分别落盘。

3. **串行诊断表述边界。** 可称“带2.5/2Hz计划时间表的串行回放及相对计划迟到”，不能称“实际承受2.5/2Hz到达率时的后端积压”。没有独立到达，发送器与服务串行耦合；迟到不是后端排队时间。同offset只比较offset的std::sort加上首条NO_DATA证实同刻顺序未受约束；应明确发送次序，实际完成时允许具名NO_DATA，不强制用伪等待让所有请求成功。

4. **R08/R09/R12/R13静态问题也复核成立。** B2更新/可见/placement多次30s等待，重试改request.expected_map_revision，guard原因被随后TIMEOUT覆盖；候选落盘只有数量、NO_模糊归一；resources只有tick差量，没有注释声称的rusage实现；replay只比较state且定位可能跨组重复。这些不能以O实际调用过solver来替代合法性和截止证明。C2整体BLOCKED可保留，但fixture20状态PASS不能保留；O仅保留真实链调用观察，候选合法与reset恢复等仍按R05/R09核证。

5. **撤回必须覆盖全部受影响gate。** C1正式工具假通过为FAIL；C3完整比较资格NOT_EVALUATED（G/G、O/O原值作为有限复现性观察保留，不是全资格）；C4完整正确性及账本待重判，不能沿用PASS；C5双后端业务BLOCKED且O候选合法性待证；C6工具协议FAIL、目标开放环性能NOT_EVALUATED；C7统计及计费FAIL；C0/C8归档独立验证未证，不沿用PASS。C2缺能力BLOCKED不掩盖其fixture检查器缺陷。原SUMMARY/VERDICT/junit为历史工件不覆盖，新判定须单列，不能仅聊天修正而引用旧绿色文件作为当前证据。

## Acceptance

维持R01–R14原清单与集中返修顺序。资源保护修复包括进程集合去重与互斥归属、工具成本单列、实际阈值计费验证；属于R12已有要求。run793的重复PID及超窗成功应作为正式判官有限反例，补采前先在非计分行为预演闭合。B1时间仅作instrumented_diagnostic，计时边界不对称时“方向性参考”也不得用于后端选型或性能排名。未重开结构整理/reset历史验收，不派发新产品实现、不合master。

## Verification

核对15f56d73代码、冻结合同§6、原线程撤回Reply；独立解析全部12个B3窗口事件与6个资源触发组的runner/resources。原始文件只读；派生核对结果写入新的review目录。未执行正式judge（它仍有已知缺陷）、ROS或新计分。

## Pointers

- docs/agents/reviews/2026-11-05_1416_occ-compare-consolidated-open-items.md
- docs/plans/OCC_DUAL_BACKEND_DATA_ACCEPTANCE_G3_20261104.md
- docs/agents/discuss/2026-11-04_2200_occ-dual-backend-compare-claude-g3.md
- docs/status/evidence/occ_dual_backend_compare_20261104/review_20261105_1426/independent_checks.json
- /tmp/elfin-occ-compare-g3/scripts/occ_compare_g3/runner.py
- /tmp/elfin-occ-compare-g3/scripts/occ_compare_g3/resources.py
