# 2026-11-08 -- G3C C1–C10 readiness review

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- model: unknown
- role: reviews
- agent: codex
- cli: codex
- status: done

## Summary

requests_changes。核对工具 HEAD 5667a427943582dcabdfcb29cf213ad776e18d67 与盘上 VERDICT_g3c；未运行产品、未修改归档。C1–C10 完成声明不成立，继续停止冻结与补采。本次是就绪复核，不是完整工具正确性背书。以下均对应 1622 已列要求。

## Findings

1. **C10 清单与正式判定冲突。** REJUDGE_INVENTORY.json 为 180 PASS/4 NE，但 run04/05/07 的 VERDICT_g3c 均 A1 FAIL。run04 另有 K05/stale deadline_retry_reset（四组）、R05 recovery on pre-injection epoch；run07 四个 K01 组独立 oracle 拒候选、R12 双侧 fact_missing_ne(old-stream-refused)。不能从该清单推导仅补 R03/R12。先解释并修复逐 ID 清单漏掉组级/独立 oracle/正式门问题的聚合路径；保留规则错误与载荷缺失的区别。
2. **C7 仍非所述正式入口控制。** judge.py:1654–1785：f03 直接调用 _k01_independent_oracle，f04 调 recompute_case，f05 调 verify_candidate；f01/f02 直接调用 judge_archive，未检 CLI 退出码。其 any(gate != PASS) 条件连健康归档也满足：盘上 f00 A1 FAIL、A5 regression/replay FAIL，多门 NE。不能把这些已有失败当变异拒绝证明。每族必须在同入口健康对照下证明新增目标规则及顶层退出变化。
3. **C1 未接驱动、加载问题未接判官。** ledger.py EventLedger.emit 仍写 schema_version=1、json.dumps，未调用 validate_event。load_events 把问题转成 _ledger_problems 伪事件；judge.py 无该事件处理分支。新 schema 模块存在不等于边界接线完成；必须从真实写入到门状态做行为控制，不能仅测函数。
4. **C9 只收集实例，未核验实例义务。** a0_verify.py:178/184 的 instance_roles 仅初始化/填入，无后续读取；缺失实例默认 unknown。逐路径并集不能证明每个重启实例履行自身输入义务。
5. **C3 外部绑定仍可缺省。** judge.py:541 接受 candidate_ids_sha256=None；候选无 ID 时退回数组序号。ID 集摘要本身也不绑定坐标/尺寸/yaw 等完整载荷。缺字段须 NE，冲突须拒；与同一真实响应和已接纳地图绑定，不能用可重用的序号集代替。
6. **K01 必需正例尚未闭合。** SUPPLEMENT_MATRIX_G3C.md 同时写 K01 全 PASS 与 G 正例 NE；后者不能从必需矩阵移出。零 free 只证明这些 surface 载荷，不足证明 G 投影所有输入均不能产生 free。O 的 confidence 声明不替代几何合法性；run07 oracle 已拒四组候选，因此不认可无条件“O 正例成立”。occupied 边缘交叠需先核对坐标/高度/半开格及独立参考，判官错误则修判官，实际违规则进入对应产品/适配修复，不以不归因消除验收阻断。

## Acceptance

保持 C11 停止线。沿现有 C1–C10 补齐接线与业务断言，不新增实验指标。正式入口负例须健康对照可通过、违例具名拒绝、缺证具名 NE；离线重判后生成内容绑定的逐 ID 与组/全局问题清单，二者不得互相覆盖。由该清单重新产生补采矩阵；R03/R12 是两类 case、双侧共四个执行单元，不是已获准的完整矩阵。

## Pointers

- docs/agents/reviews/2026-11-07_1622_occ-g3-full-requirement-audit.md
- docs/plans/OCC_COMPAT_EVENT_CONTRACT_G3C_20261107.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/REJUDGE_INVENTORY.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/SUPPLEMENT_MATRIX_G3C.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/{run04,run05,run07}/VERDICT_g3c/VERDICT.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/A1_selftest_g3c_tools/formal_controls/

## Historical provenance

Imported from `docs/agents/reviews/2026-11-08_0033_occ-g3c-readiness-review.md`; original SHA-256 `58162f477dc5fdd3a1014e2f66319d48e569383079cad785048367df7feee96a`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `model`: unknown. Original header/combined fields, explicit linked thread identities and available per-path Git history do not establish this field. Adjacent notes/current agent are not evidence.
