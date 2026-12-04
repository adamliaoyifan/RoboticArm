# 2026-11-18 -- 重构后 O/RGB-D 只读验收 gen3（CP0-CP7）

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- outcome: blocked
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: O-RGBD-INTEGRATION
- thread: 2026-11-18_1357_post-refactor-acceptance-claude-g3.md
- revision: efb4976b（基线 2d07d1b7 含修复 df5c4e5e；以来仅 docs）
- plan_revision: 4381bea4

## Summary

gen2 stop-ack 后领取 gen3。修复验证全绿：CP0（2627/2629+3 修复文件一致）、CP1
（261/261+6/6+12/12）、CP2 **455/455 父用例 0 失败 0 skip + 153 subtests**（收集=期望
集合相等）、CP3 复用 gen1 11/11（新身份证明 all_equal=true，new_runs=0）、CP4
baseline 50/50+migration 拒付 pending 27。**CP5 预演 pass：STARTUP_READY 1/1 尝试 35.2s**
（已知 URDF 竞态未发生，重试机制未用）。**CP6 三箱 fail**：441.3s 计分战役，
**箱1 全链 COMPLETE**（attach/carry/place/release/finalize 全走通，execute 169.1s），
**箱2 execution_failed@CARRY：RIGID_PLUGIN_LOAD_UNCONFIRMED**（rigid_attachment.py:70
的 ign entity/system/add 空响应/超时；同会话箱1 attach 成功；分类 unknown 仅记录），
箱3 unattempted → 1/3，AND 门不满足。driver 已开始=计分预算耗尽，无重试。次级记录：
失败窗 map 边界采集 OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH。全战役保护集
漂移=0，零源码改动。scoped=fail（不写 PASS_SCOPED_O_RGBD_THREE_BOX）；
whole_project=incomplete（hardware executor/迁移 pending/备份前缀债务保留）。blocked 收口。

## Verification

- CP2：attempt03/offline/（junit.xml 455 父用例、collect_vs_expected.json identical）
- CP3：attempt03/native/identity_proof.json（all_equal=true）
- CP4：attempt03/frame-baseline|frame-migration/、diagnostics/
- CP5：attempt03/startup/（summary.json outcome=STARTUP_READY、attempt01/）
- CP6：attempt03/three_box_start01/（driver/manifest.json completed_boxes=[box1 success]、
  driver.log CARRY_FAULT、0149-0167 failure CDR、observer_failure 环）
- 汇总：attempt03/REPORT.md、summary.json、per_box.json、timing_intervals.json、
  protection_set_final.json（0 漂移）、ARTIFACT_MANIFEST.sha256（4616 文件）
- 索引：docs/status/reviews/POST_REFACTOR_ACCEPTANCE_20261118.md（GEN3 收口节）

## Pointers

- docs/status/evidence/post_refactor_acceptance/20261118/attempt03/summary.json
- docs/agents/discuss/2026-11-18_1357_post-refactor-acceptance-claude-g3.md
- docs/status/reviews/POST_REFACTOR_ACCEPTANCE_20261118.md
