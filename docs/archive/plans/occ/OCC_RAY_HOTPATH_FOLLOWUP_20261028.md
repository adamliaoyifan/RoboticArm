# 射线热路径后续任务

- status: proposed
- base_revision: bef80d81b373bb0fe057fd6170006c68530fd9fe
- evidence: docs/status/evidence/occ_owner_b1/occ_surface_inplace_closeout_20261028/run01/FINAL_REPORT.md

## 范围

从 `bef80d81` 降低 `castFreeRay` 里的域判定和 free 集合插入成本。这是 `bef80d81` 上 12 个 Off 窗里 integrate 仍过不了原数字门的剩余部分：30k P95 约 1.11–1.15 s、max 约 1.13–1.17 s；100k P95 约 2.07–2.23 s，max 低于 5 s。

不恢复逐格时钟。不改概率、域边界、命中优先、Surface 按块汇总，也不把 domain 初始化移出首次 Surface 总时间。

## 验收

沿用四组 O5、Off、`surface=true`、`discretize=false`。每组 3 窗，每窗 3 预热加 30 计分，并保留全新 domain 首查每组 30 次。概率树和列摘要必须与 `bef80d81` 逐帧一致。产品门仍是 30k integrate P95 ≤ 500 ms、max ≤ 1000 ms，100k ≤ 2000/5000，acquire、ROI、预热 Surface ≤ 100/250，首查 Surface 单独用同一 100/250。首查不能用预热成绩代替。
