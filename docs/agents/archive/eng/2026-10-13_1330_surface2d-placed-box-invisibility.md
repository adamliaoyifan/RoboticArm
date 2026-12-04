# surface_2d 看不见已放箱 A：离线根因归因（2026-10-13）

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_status: unknown
- status: open
- cli: unknown
- model: unknown
- role: eng
- agent: claude
- 运行对象: docs/status/evidence/base_container_tf/2026-10-12_yaw180_atlas_pack（4f53c9b + 45 未提交改动, 2026-10-12）
- 结论状态: 机制已证到只剩一个无法离线判定的环节（见"边界"）

## 现象

box_02（slot A）放置成功后，4 份 surface_2d dump（box_02_ok…box_05）
全部 rev 2、1170 unknown / 30 free / 最大高度 0；slot B traverse 的
occupancy 检查 objects=0。已放箱对 cargo map 完全不可见。

## 已证事实链（全部离线复核）

1. **v2 add 的 mark 执行了**。mapper 修订号写入点只有
   `mark/unmark/reset/integrate(有观测)`（cargo_volume_mapper.py
   :169/:476/:592/:618）。全新 mapper 初始 rev=1（构造+reset），一次
   mark 后 rev=2。live 时间线：box_02 compute 见 rev 1 → box_03
   compute 见 rev 2；本运行无 IntegrateCargoView caller（只有
   orchestrator / cargo_map_integrate_eval_driver 有，均未跑）、无
   reset caller（只有 place_only_eval_driver 有）。唯一可能的 bumper
   就是那次 add 里的 `mark_placed_box`。
2. **栅格化写出 0 体素但照样 append+bump+返回 success**。
   `_iter_placed_box_voxels` 的 cell 区间 clamp 到网格内；中心出界
   → 空循环 → 零体素。`mark_placed_box` 无条件 append 台账、
   `_revision += 1`、返回 True。离线复现（用运行的确切参数
   inner 1.49×1.97×1.48 / center_base (0,0,1.27) / res 0.05）：
   - world 坐标 (-1.005, 1.360, 0.639) 当 container_link 直通 →
     added=True, rev 2, 0 体素, surface 1170u/30f —— 与 4 份 live
     dump **逐字段一致**；
   - 正确 container 坐标 (-0.495, -0.760, 0.639) → 400 体素、
     80 个 occupied 列、max_h 0.25（任意 yaw / 两种尺寸轴序都在
     界内可见）。
3. **30 个 free 格 = 全新 mapper 的初始产物**（iy=39 整行，墙面外
   边界带），不是扫描。即本次运行从头到尾**没有任何点云整合**，
   box_00 的 corridor_audit verdict 就是 `empty_map`。
4. **坐标是怎么进去的**：v2 消费端 `cargo_volume_mapper_node.py`
   `_on_add_v2` 以 `source_frame="container_link"` 恒等透传
   （`normalize_ledger_slot` 该模式不做任何转换）；
   `pose_from_message`/`pose_message` 全链原样拷贝 position，
   `pose_from_message` 只校验记录**自称**的 frame_id（=planner 的
   `_slot_record` 盖的 container_link 章），不校验数值真伪。
   world 数值 + container_link 标签 = `frame_contracts.py` 头部注释
   说的 "coordinates dishonestly labelled with the expected frame"，
   且现有校验拦不住。
5. **planner 侧消费同一记录血统却是对的**：box_02 候选 y 从 -0.76
   起、无 overlap；box_03 候选 y 从 -0.41 起、**overlap=56**（7×8
   格 = 恰好箱 A 足印）——`_placed_aabbs_v2` 按 container 语义消费
   `_frame_placed_records[0]`，位置正确。同一记录不可能既在界内又
   出界。
6. **MoveIt 场景里其实有箱 A**：`dumps/box_02_ok/scene.json` 的
   world_object_ids 含 `placed_0_0_0`（scene_manager 腿，基类
   place_smoke_driver.py:631，成功）。**review 2026-10-13_1135 的
   "MoveIt 场景里也没有箱 A" 需要更正**：瞎的是 cargo map 腿，不
   是场景腿。但 review 的核心结论（在线检查对箱 A 盲）成立——
   traverse occupancy 检查读的是 cargo map。
7. **driver 不验收 add 结果**（当前树）：pack_eval_driver.py:541
   `if add is not None:` 只看调用没抛异常，不看
   `response.success`/`resulting_map_revision`；service 侧所有拒绝
   路径（gate/guard/slot decode/measured_source）都是 success=False
   静默返回。`extras.add_placed` 被基类的 scene 成功消息占用
   （"added placed_0_0_0"），cargo-map 腿的结果无处记录。

## 边界已收窄（2026-10-13 追补：运行树谱系核定）

- 运行基线 4f53c9b 的**已提交代码里没有任何 v2 链**：planner 无
  `_handle_v2`/`_slot_record`（0 匹配）、mapper 无 `_on_add_v2`
  （0 匹配）、pack driver 的 add 还是 v1 world-pose 路径
  （`_add_request(self._slot_world_msg(slot))`）。
- 而 run 证据证明 v2 链确实执行了（PoseContractV2 记录、
  container_link 语义、rev-bump 签名）⇒ **全部 v2 行为来自当天
  45 个未提交文件——迁移半途的混合态**：v2 组件叠在 pre-v2 基线
  上，driver 侧混着 v1 的 world-pose 习惯，world 数值带
  container_link 标签进 add。
- typed v2 caller 迁移随后分两步提交补完：`8420cc9`（migrate
  cargo-map and pack drivers onto typed v2 clients）→ `88fa743`
  （complete v2 caller migration，标题即言"补完"），两者均已在
  master b1de4cb（ancestry 已验证）。master 上该链逐跳复读自洽：
  planner 发 `center_container` → 适配器原样 → mapper 恒等透传。
- 因此"哪一行送进 world 数值"已不必钉：那一行只存在于已消失的
  脏树里，其补完提交已在 master。剩余的不确定性只有一条——
  master 重跑是否真的绿（契约只验标签不验数值的结构性盲区仍在，
  见修复建议 1-3）。

## 修复建议（未实施；对应修订计划 item 2）

按层排序，前两条是硬闸：

1. **mapper 兜底**：`mark_placed_box` 在栅格化 0 体素时必须失败
   （出界/尺寸为零即拒），并返回计数；这是"写了等于没写"的最后一
   道防线。加回归测试：出界中心 → success=False。
2. **driver 验收**：typed add 后检查 `add.success` 与
   `add.resulting_map_revision == expected+1`，失败即置
   committed=False 并写入 ledger（别再让 scene 消息占
   `extras.add_placed`）。
3. **帧真值校验**（防 dishonest label）：v2 add 端对
   slot 位置做界内断言（中心必须在 hull 足印内），或
   `pose_from_message` 增加"数值与标签一致性"抽查。
4. **单一数据源决策的输入**：本次证据表明两条腿（scene_manager
   vs cargo map）各有各的台账、坐标语义还不一致。修订计划 item 2
   选源时应以"谁能被在线检查消费"为准——traverse occupancy 读
   cargo map，所以 cargo map 腿必须先修好，scene 腿已工作的行为
   别动。
5. **无人扫描问题**（独立但相关）：本次运行 surface 全程 empty。
   若产线流程不打算加扫描，occupancy 检查的语义就只剩"已放箱台
  账"——那 mark 路径的正确性就是唯一支柱，第 1 条更显必要。

## 验收标准（下次计分 run）

- box 放置后 surface_2d 该足印列变 occupied（≥56 格）、max_h>0、
  rev 递增且 dump 三者一致；
- slot B traverse 的 occupancy_object_count ≥ 1；
- 任何 add 失败必须在 trials.jsonl 留下非成功消息。

## 证据复现命令

```
PYTHONPATH=src/luggage_description:src/luggage_perception python3 -
from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
m=CargoVolumeMapper(inner_size=[1.49,1.97,1.48],center_base=[0,0,1.27],yaw=0.0,resolution=0.05)
m.mark_placed_box([-1.005,1.360,0.639],[0.328,0.517,0.209],yaw=0.0)  # → rev2, 0 voxel, 1170u/30f
```

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> box_02（slot A）放置成功后，4 份 surface_2d dump（box_02_ok…box_05）
> 全部 rev 2、1170 unknown / 30 free / 最大高度 0；slot B traverse 的
> occupancy 检查 objects=0。已放箱对 cargo map 完全不可见。

## Pointers

- `docs/status/evidence/base_container_tf/2026-10-12_yaw180_atlas_pack`

## Historical provenance

Imported from `docs/agents/eng/2026-10-13_1330_surface2d-placed-box-invisibility.md`; original SHA-256 `cdfd49507bcc6726fba1c02850231626a06b5ed79b82b377a1ad2a10cd0367f4`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `model`: unknown. Original header/combined fields, explicit linked thread identities and available per-path Git history do not establish this field. Adjacent notes/current agent are not evidence.
- `cli`: unknown. Original header/combined fields, explicit linked thread identities and available per-path Git history do not establish this field. Adjacent notes/current agent are not evidence.
- `historical_status`: unknown. No valid original role-note status; missing status cannot prove completion. Imported conservatively as open; original body claims remain attributed.
