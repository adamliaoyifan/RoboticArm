# 失败测试根因清单（2026-12-04）

代码：`334b827d`（合入 `feat/placement-policy-priority-20261203` 之后）+ `35754192`。
范围：合并后两套离线套件的全部 23 个失败——production 5、planning 18。
方法：`--tb=long` 取调用栈；`git diff 1b67122d HEAD` 判定模块/测试是否被合并改动；
在 `/tmp` 临时 worktree 对旧提交单跑（已删除）；对 `test_placement_scene_hints` 做了
`git bisect`。

## 结论

1. **没有一个失败能归因于“合并或清理误删了产品代码”。** 被测模块里没有任何一个是
   因为代码被删而变行为的。
2. 失败有四个来源：
   - **A 测试没跟上刻意的契约收紧或行为演进**（15 个）：产品侧是有意的 fail-closed
     修改或功能增加，测试夹具/期望停在旧版本。
   - **B master 12-02 快照带入的新模块/新传输**（6 个）：合并取了开发机工作树的
     更新代码，对应测试没同步。
   - **C 测试桩不完整**（1 个，与 B 的第 5 项是同一个失败）。
   - **D feature 分支的几何策略变更**（1 个）。
3. 需要你判断的只有两处：第 21、22 行（见下）——它们可能是真实缺陷，也可能是测试过时。

## 清单

| # | 测试 | 出错模块 | 直接原因 | 首次失败 | 类 | 建议修法 |
|---|---|---|---|---|---|---|
| 1–4 | `scripts/production/test_physics_reference_lifecycle.py::test_recorder_main_distinguishes_requested_stop_from_lost_stream`（4 个参数化） | `scripts/production/physics_reference.py` | 快照把逐次 `ign topic -e` 读取换成持续位姿流 `ReferencePoseStream`；测试夹具仍伪造 `subprocess.run`/`read`，`sample_complete` 永不为真 → 退出码 1、错误变成 `TimeoutError:REFERENCE_POSE_STREAM_TIMEOUT` | master 快照 `5dd3b73a`（12-02）；master 的 13 个提交上全部失败 | B | 改测试：给 `ReferencePoseStream` 打桩，保留“请求停止与流丢失可区分”的断言 |
| 5 | `scripts/production/test_suction_input_evidence.py::test_real_runner_finally_tears_down_owned_stub_launch_when_audit_raises` | `scripts/production/simulation.py:419` → `capture_contract.py:16` → `luggage_gazebo.operation_launch` → `launch_ros` | 快照新增 `capture_contract`，runner 审计路径开始导入 launch_ros；launch_ros 0.19.14 的 `to_parameters_list` 在导入时求值返回注解 `rclpy.parameter.Parameter`，而测试把 `rclpy` 换成没有 `parameter` 的 `SimpleNamespace` | `5dd3b73a`；`1b67122d` 上通过 | B+C | 改测试：假 `rclpy` 补 `parameter` |
| 6–16 | `test_hardware_place_replay`（10）+ `test_hardware_place_planning::test_full_select_uses_controller_offset_and_keeps_target_fixed` | `luggage_planning/deploy/typed_driver_adapter.py:584` | `select_place_path(map_source=None)` 自 11-16 起抛 `BOUND_MAP_SOURCE_REQUIRED`；生产调用方都传了，夹具没传 | `a2fdf8ce`（11-16） | A | 改夹具：传真实 `map_source` |
| 17 | `test_placement_scene_hints::test_production_slot_provider_uses_frozen_scene_when_reserving_fallbacks` | `placement_prior` 槽位提供方 | 同一次收紧后候选数 196 ≠ 8 | `a2fdf8ce`（二分确认） | A | 按新准入语义重写期望 |
| 18 | `test_operation_observation_transport::test_sensor_domain_reaches_actual_prepare_subscription` | `joint_operation/prepare_node.py:88` | 参数缺 `scene_tf_config` → `EXPLICIT_APERTURE_SCENE_CONFIG_REQUIRED`（`e9e7cb9e`，11-12） | 合并前 | A | 测试参数补 `scene_tf_config` |
| 19 | `test_vacuum::TestPlanningSceneMessages::test_apply_wraps_planning_scene_request` | `motion/planning_scene_client.py:474` | 11-24（`347f0f9b3`）RPC 收尾加了 `self._node.get_logger()`；`_FakeNode` 没有该方法 | `347f0f9b3` | A | `_FakeNode` 补 `get_logger` |
| 20 | `test_st09_release::test_attach_locks_live_tool_not_detection_stamp` | `attachment/attachment_frame_adapters.py:199/218/266` | 产品对 attach 请求现在解析两次实时工具（`stamps == [None, None]`），测试期望恰好一次；“从不用检测时间戳”这一性质仍成立 | 合并前 | A | 核对两次解析是否有意；期望改为“全部为 None” |
| 21 | `test_placement_task_slots::test_automatic_membership_matches_request_budget_and_retains_interior` | `joint_operation/prepare_node.py::_placements` | 自动成员模式返回 3712 个候选，未受 `request.candidate_limit=8` 约束 | 合并前后一致（master 代码上同样 3712） | **待判断** | `candidate_limit` 是否应约束自动模式？是→产品缺陷；否→改测试 |
| 22 | `test_native_region_coverage::test_rejected_representatives_do_not_hide_later_nominal_region_members` | `joint_operation/preparation.py`（+113/−73）、`search_schedule.py`（+37/−2） | 快照版实现与重构分支（11-26 加的测试）不同：代表点 x 集合 `{0.7, 0.1, −0.8}` ≠ `{0.7, 0.0, −0.7}` | `5dd3b73a`；`1b67122d` 上通过 | **待判断** | 快照代码是否仍满足“被拒代表点不遮蔽后续常规区域成员” |
| 23 | `test_sim_physical_attachment::test_real_node_v2_keeps_mesh_axes_and_measured_planning_separate` | attachment 几何策略 | feature 分支 `3460810f`“一厘米平面留白、不向下增高”，测试仍要求保守底面低于实测底面 | `3460810f`（合并该分支前的真实树上通过） | D | 按新策略改期望，或确认策略 |

## 局限

- `test_placement_task_slots` 与 `test_st09_release` 依赖已安装的 attachment 几何配置，
  在临时 worktree 的旧提交上会以 `ATTACHMENT_GEOMETRY_CONFIG_INVALID` 失真，
  因此“首次失败时间”只能追溯到合并前，无法给出提交号。
- `test_sim_physical_attachment` 在临时 worktree 的 master 提交上是收集错误；
  “合并 feature 分支前通过”的依据是合并前真实树的套件名单（不在 17 个失败里）。
