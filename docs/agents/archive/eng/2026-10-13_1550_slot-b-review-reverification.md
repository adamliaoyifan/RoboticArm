# slot-b plan review 四条结论的重核（2026-10-13，master b1de4cb 基线战役）

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_status: unknown
- status: open
- cli: unknown
- model: unknown
- role: eng
- agent: claude
- 对象: docs/agents/reviews/2026-10-13_1135_slot-b-plan-review.md
- 方法: b1de4cb 干净 worktree（/home/adamliao/work/elfin_master_b1de4cb，
  BASELINE_OVERLAY.md 记录全部 overlay）+ 18 次计分尝试 + 相机帧诊断
- 证据: docs/status/evidence/base_container_tf/2026-10-13_master_b1de4cb_baseline/

## 逐条重核

**1. "计划基于的代码已不在 master" —— 属实，且比 review 说的更严重。**
install 树验证：executor 只剩两行 `[ST09-I] ... removed` 墓碑注释，
`_atlas_provider` 仅 motion_executor.py:434 构造赋值、无调用方。
新增事实：**master 的 pack 基线链本身不可运行**——18 次尝试撞出 9 道门
（详见 discuss 线程表格），其中 5 道是 master 缺代码/资产：
QoSProfile import 遮蔽（8420cc9 引入）、driver 无 --frame-runtime 开关、
robot_poses 无 v2 identity/格式、INCH_SIZE_TIERS 从未合入、inch sized
模型贴图 gitignore。**review 修订计划第 1 条"用同一个 run.sh 在 master
重建基线"在纯 master 上不可行**，需先落 5 件使能（两件在另一 agent 的
dirty pack_eval/配置里，三件可从 4f53c9b 谱系移植）。

**2. "OMPL 不需要容器碰撞体" —— 维持。** scene.json 的 world_object_ids
含 airport_container_real(8000 tri)；今天对方 hullshadow 轮已按 10-12
rev3 的"按段收窄 hull 门"实跑。箱外路段天花板检查的设计决定已在落地中。

**3. "已放箱对所有规划不可见" —— 根因已定位，但 review 的一个子句需再修正。**
根因链见 2026-10-13_1330_surface2d-placed-box-invisibility.md（v2 add
收 world 坐标冒名 container_link → 出界零体素静默成功；driver 不验
success）。**再修正**：scene_manager 腿是通的（placed_0_0_0 在
MoveIt 场景里），review"MoveIt 场景里也没有箱 A"不实——但 traverse
occupancy 恰读 cargo map，结论方向不变。**master 上实测仍缺**：今天
零个 master 谱系 run 放成箱（我 18 次 + 对方 4 次全死在 detect/spawn
链），surface occupied 列验证仍待第一次成功放箱。

**4. "种子 provider 删掉或接回上游" —— 维持，且 seed_chain 在途。**
master 无调用方已验证；对方 agent 的 seed_chain.py（判定 atlas 种子
属不同分支族）已完成单测、等一次干净 launch（与基线同阻于第 9 道门）。

## 新发现：疑似 master 感知回归（第 9 道门，未解）

YOLO-World 对**画面正中、带纹理、清晰可见**的箱零检出
（detection_count=0、conf≥0.2；相机帧已抓存 /tmp/cam_diag_frame.png
并用视觉模型二次确认箱在画面中央占 15%）；bbox_fill 将箱区域打
label 3（非 cargo）。10-12（4f53c9b 谱系）同权重同 prompts 每箱检出。
对方三轮 `DETECT_FULL_GEOMETRY_REQUIRED` 疑似同族。嫌疑=b1de4cb
合并中的 perception 改动。**下一步**（离线、零 sim）：用
luggage_perception/eval/replay_evaluate.py + yolov8s-world.pt 对
留存的诊断帧离线推理——检出=节点接线问题；零检出=CLIP/权重路径问题。

## 建议的行动顺序（对修订计划的再修订）

1. 离线 YOLO 复现（上）——10 分钟，定性第 9 门。
2. 上游提交 5 件使能：QoS 修复、frame-runtime CLI、
   robot_poses.sim_deploy_update、INCH_SIZE_TIERS+inch 目录条目、
   sized 模型烘焙（generate_sized_suitcases.py 改 iter_size_tiers）。
   前两件在对方 dirty 树里，后三件在我的 worktree overlay 里，全部
   有据可查。
3. 使能落库后重跑第 1 条基线——届时才有资格谈 slot B 失败段与
   箱可见性实测。

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> **1. "计划基于的代码已不在 master" —— 属实，且比 review 说的更严重。**
> install 树验证：executor 只剩两行 `[ST09-I] ... removed` 墓碑注释，
> `_atlas_provider` 仅 motion_executor.py:434 构造赋值、无调用方。
> 新增事实：**master 的 pack 基线链本身不可运行**——18 次尝试撞出 9 道门
> （详见 discuss 线程表格），其中 5 道是 master 缺代码/资产：
> QoSProfile import 遮蔽（8420cc9 引入）、driver 无 --frame-runtime 开关、
> robot_poses 无 v2 identity/格式、INCH_SIZE_TIERS 从未合入、inch sized
> 模型贴图 gitignore。**review 修订计划第 1 条"用同一个 run.sh 在 master
> 重建基线"在纯 master 上不可行**，需先落 5 件使能（两件在另一 agent 的
> dirty pack_eval/配置里，三件可从 4f53c9b 谱系移植）。

## Pointers

- `docs/agents/reviews/2026-10-13_1135_slot-b-plan-review.md`
- `docs/status/evidence/base_container_tf/2026-10-13_master_b1de4cb_baseline/`

## Historical provenance

Imported from `docs/agents/eng/2026-10-13_1550_slot-b-review-reverification.md`; original SHA-256 `862281fb4d88c04501680ae1ce50666cca6f7d5689647c6f74b124996314aa30`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `model`: unknown. Original header/combined fields, explicit linked thread identities and available per-path Git history do not establish this field. Adjacent notes/current agent are not evidence.
- `cli`: unknown. Original header/combined fields, explicit linked thread identities and available per-path Git history do not establish this field. Adjacent notes/current agent are not evidence.
- `historical_status`: unknown. No valid original role-note status; missing status cannot prove completion. Imported conservatively as open; original body claims remain attributed.
