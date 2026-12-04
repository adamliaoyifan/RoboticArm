# 2026-11-18 -- 重构后 O/RGB-D 只读验收 gen2（CP0-CP7）

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- outcome: blocked
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: O-RGBD-INTEGRATION
- thread: 2026-11-18_1201_post-refactor-acceptance-claude-g2.md
- revision: 642cae7a（基线 81840996=F19/F24 修复；以来仅 docs）
- plan_revision: fb0d0a9c（继承 gen1 计划 4a5e2d08）

## Summary

gen1 stop-ack 后领取 gen2。修复验证全绿：CP1（build+261/261+补充）、CP2 **394/394 父用例
0 fail/0 skip + 141 subtests 全过**（期望集精确匹配）、CP3 凭身份证明**复用** gen1 原生 11/11
（3 native 可执行+observer_node+5 fixture 源与 gen1 锚点字节全等；gen1→gen2 源漂移仅
test_frame_contracts.py；new_runs=0）、CP4 frame baseline exit0 50/50 + migration 预期 exit2
拒付（pending 27），call_routes/packing/prepare 过、hardware_pick 先在债务保留不阻断。
**CP5 预演败于已知先在竞态**：`CONTROLLER_MANAGER_SERVICE_UNAVAILABLE after 45s`，签名
`connected to service!!`+`Received URDF`=0（sim-lifecycle 记录 ~1/20 gz_ros2_control URDF race），
非重构回归；合同 rehearsal=1/no retry → 停止，CP6 未启动（三箱 0/3、预算 0/1 未消耗）。
capture_complete=true、零残留、零源码改动（全 CP 保护集 diff=0）。总判定 fail/incomplete，
blocked 收口。重派建议：新代 relaunch 预演消耗竞态后直接进三箱。

## Verification

- CP2：attempt02/offline/junit.xml（394/394）、junit_cases.json、collected_ids.txt
- CP3 复用：attempt02/native/identity_proof.json（all_equal=true）
- CP4：attempt02/frame-baseline|frame-migration/、diagnostics/call_routes.json、cp4_showargs_*.log
- CP5 失败：attempt02/startup01/（launch.log L113 签名、controller_manager/result.json、teardown.log）
- 汇总：attempt02/REPORT.md、summary.json、per_box.json（n=0）、ARTIFACT_MANIFEST.sha256（862 文件）
- 索引：docs/status/reviews/POST_REFACTOR_ACCEPTANCE_20261118.md（GEN2 收口节）

## Pointers

- docs/status/evidence/post_refactor_acceptance/20261118/attempt02/summary.json
- docs/agents/discuss/2026-11-18_1201_post-refactor-acceptance-claude-g2.md
- docs/status/reviews/POST_REFACTOR_ACCEPTANCE_20261118.md
